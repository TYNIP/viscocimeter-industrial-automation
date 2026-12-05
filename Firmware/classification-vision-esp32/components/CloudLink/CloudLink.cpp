#include "CloudLink.h"
#include "CloudCredential.h"
#include "CloudProtocol.h"
extern "C" {
#include "Camera.h"
}
#include <algorithm>
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <new>
#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_netif_sntp.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_tls.h"
#include "esp_transport_ssl.h"
#include "esp_transport_ws.h"
#include "freertos/task.h"
#include "lwip/sockets.h"

namespace {
using cloud::Id;
constexpr char host[]="vision.artmoram.com";
constexpr size_t maxJpeg=98304, headerSize=28;
constexpr size_t wireCapacity=2048, fragmentLimit=wireCapacity-8;
static_assert(wireCapacity<=CONFIG_MBEDTLS_SSL_OUT_CONTENT_LEN);
portMUX_TYPE videoLock=portMUX_INITIALIZER_UNLOCKED;
uint8_t* jpeg;
uint8_t* latest;
struct Challenge { uint32_t id; int64_t at; };
Challenge recent[12]{};
unsigned cursor, observed, validJpegs, staged;
size_t latestSize;
uint32_t videoEpoch, latestChallenge;
int64_t latestStamp, latestProofAt;
bool copying;
void remember(uint32_t id,int64_t at) {
    portENTER_CRITICAL(&videoLock);
    recent[cursor++%12]={id,at};
    portEXIT_CRITICAL(&videoLock);
}

// Match the relay's baseline, single-scan QVGA JPEG envelope before publishing a capture.
bool validCloudJpeg(const uint8_t* data, size_t size) {
    if (!data || size < 32 || size > maxJpeg || data[0] != 0xff || data[1] != 0xd8) return false;
    auto word = [data](size_t at) { return unsigned(data[at]) * 256 + data[at + 1]; };
    bool dimensions = false;
    size_t at = 2;
    while (at + 4 <= size && data[at] == 0xff) {
        const uint8_t marker = data[at + 1];
        at += 2;
        const size_t length = word(at);
        if (length < 2 || length > size - at) return false;
        if (marker == 0xc0) {
            if (dimensions || length < 11 || data[at + 2] != 8 || word(at + 3) != 240 ||
                word(at + 5) != 320 || length != 8u + 3u * data[at + 7]) return false;
            dimensions = true;
        }
        if (marker == 0xda) {
            if (!dimensions || length < 8 || length != 6u + 2u * data[at + 2]) return false;
            at += length;
            const size_t start = at;
            while (at < size) {
                if (data[at++] != 0xff) continue;
                while (at < size && data[at] == 0xff) ++at;
                if (at == size) return false;
                const uint8_t code = data[at++];
                if (code == 0 || (code >= 0xd0 && code <= 0xd7)) continue;
                return code == 0xd9 && at == size && at > start + 2;
            }
            return false;
        }
        if (marker < 0xc0 || marker == 0xd8 || marker == 0xd9) return false;
        at += length;
    }
    return false;
}

// The single capture owner copies only a frame exposed after its relay challenge.
void observeFrame(const camera_fb_t* f) {
    if(!f || f->format!=PIXFORMAT_JPEG || f->width!=320 || f->height!=240)return;
    const int64_t stamp=int64_t(f->timestamp.tv_sec)*1000000+f->timestamp.tv_usec;
    Challenge proof{};
    portENTER_CRITICAL(&videoLock);
    ++observed;
    for(const auto& c:recent)
        if(c.id && c.at<=stamp && c.at>proof.at)proof=c;
    const uint32_t epoch=videoEpoch;
    if(proof.id)copying=true;
    portEXIT_CRITICAL(&videoLock);
    if(!proof.id)return; // No viewer or no nonce preceding this exposure.
    const bool valid=validCloudJpeg(f->buf,f->len);
    if(valid)memcpy(latest+headerSize,f->buf,f->len);
    portENTER_CRITICAL(&videoLock);
    copying=false;
    if(valid && epoch==videoEpoch) {
        ++validJpegs;
        latestSize=f->len;latestStamp=stamp;latestProofAt=proof.at;latestChallenge=proof.id;++staged;
    }
    portEXIT_CRITICAL(&videoLock);
}
void cancelVideo() {
    portENTER_CRITICAL(&videoLock);
    ++videoEpoch;latestSize=0;
    for(auto& c:recent)c={};
    portEXIT_CRITICAL(&videoLock);
}
bool staReady(struct ifreq& iface) {
    auto* sta=esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    esp_netif_ip_info_t ip{}; esp_netif_dns_info_t dns{};
    return sta && esp_netif_get_default_netif()==sta && esp_netif_is_netif_up(sta) &&
        esp_netif_get_ip_info(sta,&ip)==ESP_OK && ip.ip.addr && ip.gw.addr &&
        esp_netif_get_dns_info(sta,ESP_NETIF_DNS_MAIN,&dns)==ESP_OK &&
        dns.ip.type==ESP_IPADDR_TYPE_V4 && dns.ip.u_addr.ip4.addr &&
        esp_netif_get_netif_impl_name(sta,iface.ifr_name)==ESP_OK && iface.ifr_name[0];
}

struct Connection {
    esp_transport_handle_t ws{},tls{};
    Id device{};
    uint32_t challenge{},frameSeq{};
    int64_t challengeAt{},nextVideo{};
    bool demand{}, heartbeatPending{}, fragmented{};
    unsigned reportedFrames{};
    uint64_t bytesSent{}, reportedBytes{};
    unsigned fps{5}, beats{}, frames{}, frameDrops{};
    size_t videoOffset{}, videoSize{}, messageSize{};
    size_t wireSize{}, wireSent{}, fragmentBytes{};
    char pong[125]{};
    int pongSize{-1};
    uint8_t wire[wireCapacity]{}, wireOp{};
    bool closing{}, helloPending{};
    char closeData[125]{};
    size_t closeSize{};
    unsigned attempts{}, retries{}, shortWrites{}, lastObserved{}, lastValid{}, lastStaged{};
    int64_t progressAt{}, messageAt{}, nextReport{}, nextBeat{}, captureAge{}, nextRetry{};
    int lastWrite{}, pollMisses{};
    const char* reason{"connect"};
    char part[2048]{};
    bool fail(const char* why) { reason=why; return false; }
    char dev[37]{},msg[2049]{},out[440]{};

    // One immutable masked frame and one accepted offset for every opcode.
    bool pump(int64_t now) {
        if(!wireSize)return true;
        if(now-progressAt>=1000000)return fail("TLS write stalled");
        const int writable=esp_transport_poll_write(ws,0);
        if(writable<0)return fail("TLS write poll");
        if(!writable){++pollMisses;++retries;nextRetry=now+1000;return true;}
        const int n=lastWrite=esp_transport_write(tls,(const char*)wire+wireSent,wireSize-wireSent,10);
        if(n==0 || n==ESP_TLS_ERR_SSL_WANT_WRITE || n==ESP_TLS_ERR_SSL_WANT_READ) {
            ++retries;nextRetry=now+1000;return true;
        }
        if(n<0 || size_t(n)>wireSize-wireSent)return fail("TLS write error");
        wireSent+=size_t(n);progressAt=esp_timer_get_time();nextRetry=0;
        if(wireSent!=wireSize){++shortWrites;return true;}
        wireSize=0;
        if((wireOp&15)==0 || (wireOp&15)==2) {
            videoOffset+=fragmentBytes;
            if(videoOffset==videoSize) {
                bytesSent+=videoSize-headerSize;
                if(++frames==1)ESP_LOGI("CloudLink","First JPEG sent (%u bytes)",unsigned(videoSize-headerSize));
                videoSize=videoOffset=0;
            }
        }
        return wireOp!=0x88 || fail("peer close");
    }
    bool transmit(uint8_t op,const void* payload,size_t size) {
        if(wireSize || size>fragmentLimit)return fail("invalid TX frame");
        const auto* src=static_cast<const uint8_t*>(payload);
        size_t header=2;wire[0]=wireOp=op;
        if(size<=125)wire[1]=uint8_t(0x80|size);
        else {wire[1]=0xfe;wire[2]=uint8_t(size>>8);wire[3]=uint8_t(size);header=4;}
        auto* mask=wire+header;esp_fill_random(mask,4);
        for(size_t i=0;i<size;++i)wire[header+4+i]=src[i]^mask[i%4];
        lastWrite=0;pollMisses=0;wireSent=0;wireSize=header+4+size;progressAt=esp_timer_get_time();
        return pump(progressAt);
    }
    bool text() {return transmit(0x81,out,strlen(out));}
    bool heartbeat() {
        heartbeatPending=false;
        snprintf(out,sizeof(out),"{\"v\":1,\"type\":\"heartbeat\",\"device\":\"%s\",\"challenge\":%" PRIu32 "}",dev,challenge);
        ++beats;
        return text();
    }
    bool input(int size,int64_t now) {
        cloud::Input in{};const auto type=cloud::parse(msg,size,in);
        if(type==cloud::Event::Welcome && !device.valid()){
            device=in.device; cloud::uuidText(device,dev);
            ESP_LOGI("CloudLink","Welcome received; sending hello");
            helloPending=true;return true;
        }
        if(!device.valid())return false;
        if(type==cloud::Event::Demand){
            if (demand!=in.demand) ESP_LOGI("CloudLink","Video demand %s",in.demand?"on":"off");
            demand=in.demand;fps=in.fps;
            if(!demand)cancelVideo();
            return true;
        }
        if(type==cloud::Event::Challenge){
            challenge=in.challenge; challengeAt=now;
            heartbeatPending=true;
            if(demand)remember(challenge,now);
            return true;
        }
        return false;
    }
    bool video(int64_t now) {
        if (!videoSize) {
            if (!jpeg || !demand) return true;
            if(now<nextVideo)return true;
            const int writable=esp_transport_poll_write(ws,0);
            if(writable<0)return fail("video poll");
            if(!writable)return true; // Capture can replace a frame until transmission starts.
            portENTER_CRITICAL(&videoLock);
            if(!copying && latestSize && (now-latestStamp>300000 || now-latestProofAt>650000)) {
                latestSize=0;++frameDrops;
            }
            uint32_t id=0;
            if(!copying && latestSize) {
                std::swap(jpeg,latest);id=latestChallenge;videoSize=headerSize+latestSize;
                latestSize=0;captureAge=now-latestStamp;
            }
            portEXIT_CRITICAL(&videoLock);
            if(!id)return true;
            if(frameSeq==UINT32_MAX)return fail("video sequence exhausted");
            cloud::jpegHeader(jpeg,device,++frameSeq,id);
            nextVideo=now+1000000/fps;videoOffset=0;++attempts;
        }
        if(wireSize)return pump(now);
        fragmentBytes=std::min(fragmentLimit,videoSize-videoOffset);
        const uint8_t op=(videoOffset?0:2)|(videoOffset+fragmentBytes==videoSize?0x80:0);
        return transmit(op,jpeg+videoOffset,fragmentBytes);
    }

    bool sendPong() {
        const int n=pongSize;pongSize=-1;
        return transmit(0x8a,pong,n);
    }

    bool receive(int64_t now) {
        int n=esp_transport_read(ws,part,sizeof(part),180);
        if(n<0)return fail("frame read");
        const auto op=esp_transport_ws_get_read_opcode(ws);
        if(op==WS_TRANSPORT_OPCODES_NONE)return true;
        const int total=esp_transport_ws_get_read_payload_len(ws);
        if(total<n || total>int(sizeof(part)))return fail("invalid frame size");
        while(n<total) {
            const int more=esp_transport_read(ws,part+n,total-n,180);
            if(more<=0)return fail("incomplete frame");
            n+=more;
        }
        if(op==WS_TRANSPORT_OPCODES_PING) {
            if(n>int(sizeof(pong)))return fail("invalid ping");
            memcpy(pong,part,n);pongSize=n;
            return wireSize || sendPong();
        }
        if(op==WS_TRANSPORT_OPCODES_PONG)return true;
        if(op==WS_TRANSPORT_OPCODES_CLOSE) {
            const unsigned code=n>=2?(uint8_t(part[0])<<8 | uint8_t(part[1])):1005;
            ESP_LOGI("CloudLink","Peer close code %u",code);
            (void)code;
            if(n>int(sizeof(closeData)))return fail("invalid close");
            memcpy(closeData,part,n);closeSize=n;closing=true;
            cancelVideo();
            return true;
        }
        if(op!=(fragmented?WS_TRANSPORT_OPCODES_CONT:WS_TRANSPORT_OPCODES_TEXT) ||
           messageSize+size_t(n)>sizeof(msg)-1)return fail("invalid text framing");
        if(!fragmented)messageAt=now;
        memcpy(msg+messageSize,part,n);messageSize+=n;
        fragmented=!esp_transport_ws_get_fin_flag(ws);
        if(fragmented)return true;
        const int size=int(messageSize);messageSize=0;
        reason="application message";
        return input(size,messageAt);
    }

    bool serviceTx(int64_t now) {
        if(wireSize)return pump(now);
        if(closing)return transmit(0x88,closeData,closeSize);
        if(pongSize>=0)return sendPong();
        if(helloPending) {
            helloPending=false;
            snprintf(out,sizeof(out),"{\"v\":1,\"type\":\"hello\",\"device\":\"%s\"}",dev);
            return text();
        }
        if(videoSize)return video(now); // Finish a fragmented message before sending application text.
        if(heartbeatPending && now>=nextBeat) {
            nextBeat=now+400000;
            if(!heartbeat())return false;
            if(wireSize)return true;
        }
        return video(now);
    }

    bool run() {
        const int64_t start=esp_timer_get_time();
        nextReport=start+30000000;
        portENTER_CRITICAL(&videoLock);lastObserved=observed;lastValid=validJpegs;lastStaged=staged;portEXIT_CRITICAL(&videoLock);
        for(;;) {
            struct ifreq iface{};
            const int64_t now=esp_timer_get_time();
            if(!staReady(iface))return fail("STA route lost");
            if(now-(challengeAt?challengeAt:start)>5000000)return fail("relay challenge timeout");
            const int readable=closing?0:esp_transport_poll_read(ws,(wireSize||videoSize)?0:5);
            if(readable<0)return fail("socket poll");
            if(readable && !receive(now))return false;
            if(!serviceTx(esp_timer_get_time()))return false;
            if(wireSize && nextRetry && !readable)vTaskDelay(1);
            if(now>=nextReport) {
                unsigned o,v,s;
                portENTER_CRITICAL(&videoLock);o=observed;v=validJpegs;s=staged;portEXIT_CRITICAL(&videoLock);
                ESP_LOGI("CloudLink","30s capture=%u valid=%u staged=%u JPEG=%u bytes=%lu dropped=%u ageMs=%d short=%u retries=%u heap=%u psram=%u",
                         o-lastObserved,v-lastValid,s-lastStaged,frames-reportedFrames,(unsigned long)(bytesSent-reportedBytes),
                         frameDrops,int(captureAge/1000),shortWrites,retries,unsigned(heap_caps_get_free_size(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT)),
                         unsigned(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)));
                reportedFrames=frames; reportedBytes=bytesSent;
                lastObserved=o;lastValid=v;lastStaged=s;
                nextReport=now+30000000;
            }
        }
    }
};

bool openSocket(Connection& c,struct ifreq& iface) {
    c.tls=esp_transport_ssl_init();
    c.ws=c.tls?esp_transport_ws_init(c.tls):nullptr;
    if(!c.ws)return false;
    esp_transport_ssl_crt_bundle_attach(c.tls,esp_crt_bundle_attach);
    esp_transport_ssl_set_interface_name(c.tls,&iface);
    esp_transport_ws_config_t cfg{};cfg.ws_path="/ws/device";
    cfg.propagate_control_frames=true;cfg.headers="X-Device-ID: v01-camera\r\n";cfg.auth="Bearer " CLOUD_DEVICE_TOKEN;
    if(esp_transport_ws_set_config(c.ws,&cfg)!=ESP_OK || esp_transport_connect(c.ws,host,443,4500)!=0)return false;
    const int fd=esp_transport_get_socket(c.tls),enabled=1;
    const timeval sendTimeout{0,20000};
    if(setsockopt(fd,IPPROTO_TCP,TCP_NODELAY,&enabled,sizeof(enabled))<0 ||
       setsockopt(fd,SOL_SOCKET,SO_SNDTIMEO,&sendTimeout,sizeof(sendTimeout))<0)
        ESP_LOGW("CloudLink","Socket timing options unavailable");
    return true;
}
void closeSocket(Connection& c) {
    if(c.ws){esp_transport_close(c.ws);esp_transport_destroy(c.ws);}
    if(c.tls)esp_transport_destroy(c.tls);
}

void worker(void*) {
    static Connection c;
    uint32_t backoff=1000;
    bool clockStarted=false;
    for(;;) {
        struct ifreq iface{};
        if(!staReady(iface)){vTaskDelay(pdMS_TO_TICKS(1000));continue;}
        if(!clockStarted) {
            esp_sntp_config_t cfg=ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
            auto err=esp_netif_sntp_init(&cfg);clockStarted=err==ESP_OK||err==ESP_ERR_INVALID_STATE;
        }
        if(time(nullptr)<1704067200){vTaskDelay(pdMS_TO_TICKS(1000));continue;}
        // Reinitialize the static buffers in place so TLS retains the worker stack.
        new (&c) Connection{};
        const int64_t start=esp_timer_get_time();
        if(openSocket(c,iface)) {ESP_LOGI("CloudLink","Verified TLS; device WebSocket opened");c.run();}
        if(c.ws && !c.device.valid()) ESP_LOGI("CloudLink","Upgrade HTTP status %d",esp_transport_ws_get_upgrade_request_status(c.ws));
        cancelVideo();closeSocket(c);
        if(c.device.valid() && esp_timer_get_time()-start>15000000)backoff=1000;
        ESP_LOGW("CloudLink","Disconnect: %s; beats=%u JPEG=%u; TX op=%02x bytes=%u/%u rc=%d retries=%u; retry in %u ms",c.reason,c.beats,c.frames,unsigned(c.wireOp),unsigned(c.wireSent),unsigned(c.wireSize),c.lastWrite,c.retries,unsigned(backoff));
        vTaskDelay(pdMS_TO_TICKS(backoff+(esp_random()%400)));backoff=std::min<uint32_t>(60000,2*backoff);
    }
}
}
esp_err_t cloud_link_start(void) {
    // IDF logs the upgrade buffer (including Authorization) even on a failed write.
    esp_log_level_set("transport_ws",ESP_LOG_NONE);
    jpeg=static_cast<uint8_t*>(heap_caps_malloc(2*(headerSize+maxJpeg),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
    latest=jpeg?jpeg+headerSize+maxJpeg:nullptr;
    if(!jpeg)return ESP_ERR_NO_MEM;
    if(xTaskCreate(worker,"cloud_link",8192,nullptr,2,nullptr)!=pdPASS){
        heap_caps_free(jpeg);jpeg=latest=nullptr;return ESP_ERR_NO_MEM;
    }
    camera_observe_frames(observeFrame);
    return ESP_OK;
}
