#include <stdlib.h>
#include <string.h>

#include "Calibration.h"
#include "Camera.h"
#include "config/vision_config.h"
#include "esp_heap_caps.h"
#include "esp_partition.h"
#include "esp_rom_crc.h"

#define SLOT_COUNT 2
#define SLOT_SIZE (128 * 1024)
#define CALIBRATION_SUBTYPE 0x40
#define RECORD_MAGIC UINT32_C(0x424c4143)  // CALB
#define LEGACY_RECORD_VERSION 1
#define RECORD_VERSION 2
#define COMMIT_MARKER UINT32_C(0x54494d43)  // CMIT
#define IO_CHUNK_SIZE 512

// Version 2 stores the acquisition and preprocessing ID before the CRC.
enum {
    MAGIC_OFFSET = 0,
    VERSION_OFFSET = 4,
    SEQUENCE_OFFSET = 8,
    WIDTH_OFFSET = 12,
    HEIGHT_OFFSET = 14,
    SIZE_OFFSET = 16,
    ROIS_OFFSET = 20,
    ROI_BYTES = 8,
    ACQUISITION_ID_OFFSET = ROIS_OFFSET + ROI_COUNT * ROI_BYTES,
    CRC_OFFSET = ACQUISITION_ID_OFFSET + 4,
    COMMIT_OFFSET = CRC_OFFSET + 4,
    IMAGE_OFFSET = COMMIT_OFFSET + 4,
};

_Static_assert(ROI_COUNT == 6, "Changing ROI_COUNT requires a new record version");
_Static_assert(IMAGE_OFFSET + CALIBRATION_IMAGE_SIZE <= SLOT_SIZE, "Reference must fit in one slot");
_Static_assert(CALIBRATION_IMAGE_SIZE % IO_CHUNK_SIZE == 0, "Image must fit whole I/O chunks");

typedef struct {
    uint32_t sequence;
    uint32_t crc;
    bool valid;
    bool compatible;
} calibration_slot_t;

static uint16_t read_u16(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static uint32_t read_u32(const uint8_t *data)
{
    return (uint32_t)read_u16(data) | ((uint32_t)read_u16(data + 2) << 16);
}

static void write_u16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

static void write_u32(uint8_t *data, uint32_t value)
{
    write_u16(data, (uint16_t)value);
    write_u16(data + 2, (uint16_t)(value >> 16));
}

static const esp_partition_t *find_partition(void)
{
    const esp_partition_t *partition = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, CALIBRATION_SUBTYPE, "calibration");

    if (partition == NULL || partition->size != SLOT_COUNT * SLOT_SIZE ||
        partition->encrypted || partition->erase_size == 0 ||
        partition->address % partition->erase_size != 0 ||
        SLOT_SIZE % partition->erase_size != 0) {
        return NULL;
    }
    return partition;
}

static uint32_t reference_profile_id(void)
{
    // Keep references from the unfiltered pipeline compatible when blur is disabled.
    uint32_t preprocessing_id = VISION_GAUSSIAN_BLUR_ENABLED ? IMAGE_GAUSSIAN_BLUR_PROFILE : 0;
    return camera_acquisition_id() ^ preprocessing_id;
}

static esp_err_t read_slot(const esp_partition_t *partition, size_t offset,
                           const roi_t rois[ROI_COUNT], uint32_t marker,
                           calibration_slot_t *slot, uint8_t *image)
{
    *slot = (calibration_slot_t){0};
    uint8_t header[IMAGE_OFFSET];
    esp_err_t err = esp_partition_read(partition, offset, header, sizeof(header));
    if (err != ESP_OK) return err;

    uint32_t version = read_u32(header + VERSION_OFFSET);
    bool legacy = version == LEGACY_RECORD_VERSION;
    size_t crc_offset = legacy ? ACQUISITION_ID_OFFSET : CRC_OFFSET;
    size_t commit_offset = crc_offset + 4;
    size_t image_offset = commit_offset + 4;

    if (read_u32(header + MAGIC_OFFSET) != RECORD_MAGIC ||
        (!legacy && version != RECORD_VERSION) ||
        read_u16(header + WIDTH_OFFSET) != ROI_IMAGE_WIDTH ||
        read_u16(header + HEIGHT_OFFSET) != ROI_IMAGE_HEIGHT ||
        read_u32(header + SIZE_OFFSET) != CALIBRATION_IMAGE_SIZE ||
        read_u32(header + commit_offset) != marker) {
        return ESP_OK;
    }

    // A legacy record can be preserved, but its profile is unknown.
    bool compatible = !legacy && read_u32(header + ACQUISITION_ID_OFFSET) == reference_profile_id();
    for (int i = 0; i < ROI_COUNT; i++) {
        const uint8_t *fields = header + ROIS_OFFSET + i * ROI_BYTES;
        roi_t stored = {
            .x = read_u16(fields), .y = read_u16(fields + 2),
            .width = read_u16(fields + 4), .height = read_u16(fields + 6)
        };
        if (!roi_is_valid(stored, ROI_IMAGE_WIDTH, ROI_IMAGE_HEIGHT)) return ESP_OK;
        if (stored.x != rois[i].x || stored.y != rois[i].y ||
            stored.width != rois[i].width || stored.height != rois[i].height) {
            compatible = false;
        }
    }

    uint32_t crc = esp_rom_crc32_le(0, header, crc_offset);
    uint8_t chunk[IO_CHUNK_SIZE];
    for (size_t i = 0; i < CALIBRATION_IMAGE_SIZE; i += sizeof(chunk)) {
        err = esp_partition_read(partition, offset + image_offset + i, chunk, sizeof(chunk));
        if (err != ESP_OK) return err;
        crc = esp_rom_crc32_le(crc, chunk, sizeof(chunk));
        if (image != NULL) memcpy(image + i, chunk, sizeof(chunk));
    }

    if (crc == read_u32(header + crc_offset)) {
        *slot = (calibration_slot_t){
            .sequence = read_u32(header + SEQUENCE_OFFSET),
            .crc = crc,
            .valid = true,
            .compatible = compatible
        };
    }
    return ESP_OK;
}

static int newest_slot(const calibration_slot_t slots[SLOT_COUNT], bool require_compatible)
{
    int newest = -1;
    for (int i = 0; i < SLOT_COUNT; i++) {
        if (!slots[i].valid || (require_compatible && !slots[i].compatible)) continue;
        if (newest == -1) {
            newest = i;
        } else {
            // Sequence numbers roll over after UINT32_MAX.
            uint32_t difference = slots[i].sequence - slots[newest].sequence;
            if (difference != 0 && difference < UINT32_C(0x80000000)) newest = i;
        }
    }
    return newest;
}

esp_err_t calibration_restore(const roi_t rois[ROI_COUNT], uint8_t **image)
{
    *image = NULL;
    if (camera_acquisition_id() == 0) return ESP_ERR_INVALID_STATE;

    const esp_partition_t *partition = find_partition();
    if (partition == NULL) return ESP_ERR_NOT_FOUND;

    calibration_slot_t slots[SLOT_COUNT];
    esp_err_t error = ESP_ERR_NOT_FOUND;
    for (int i = 0; i < SLOT_COUNT; i++) {
        esp_err_t err = read_slot(partition, i * SLOT_SIZE, rois, COMMIT_MARKER, &slots[i], NULL);
        if (err != ESP_OK) error = err;
    }

    int newest = newest_slot(slots, true);
    if (newest == -1) return error;
    uint8_t *buffer = heap_caps_malloc(CALIBRATION_IMAGE_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (buffer == NULL) return ESP_ERR_NO_MEM;

    while (newest != -1) {
        calibration_slot_t record;
        esp_err_t err = read_slot(partition, newest * SLOT_SIZE, rois, COMMIT_MARKER, &record, buffer);
        if (err == ESP_OK && record.valid && record.compatible) {
            *image = buffer;
            return ESP_OK;
        }
        error = err == ESP_OK ? ESP_ERR_INVALID_CRC : err;
        slots[newest].valid = false;
        newest = newest_slot(slots, true);
    }

    free(buffer);
    return error;
}

static esp_err_t write_image(const esp_partition_t *partition, size_t offset, const uint8_t *image)
{
    uint8_t chunk[IO_CHUNK_SIZE];
    for (size_t i = 0; i < CALIBRATION_IMAGE_SIZE; i += sizeof(chunk)) {
        memcpy(chunk, image + i, sizeof(chunk));
        esp_err_t err = esp_partition_write(partition, offset + i, chunk, sizeof(chunk));
        if (err != ESP_OK) return err;
    }
    return ESP_OK;
}

static esp_err_t verify_slot(const esp_partition_t *partition, size_t offset,
                             const roi_t rois[ROI_COUNT], uint32_t marker,
                             uint32_t sequence, uint32_t crc)
{
    calibration_slot_t record;
    esp_err_t err = read_slot(partition, offset, rois, marker, &record, NULL);
    if (err != ESP_OK) return err;
    if (!record.valid || !record.compatible || record.sequence != sequence || record.crc != crc) {
        return ESP_ERR_INVALID_CRC;
    }
    return ESP_OK;
}

esp_err_t calibration_save(const roi_t rois[ROI_COUNT], const uint8_t *image)
{
    if (camera_acquisition_id() == 0) return ESP_ERR_INVALID_STATE;

    const esp_partition_t *partition = find_partition();
    if (partition == NULL) return ESP_ERR_NOT_FOUND;

    calibration_slot_t slots[SLOT_COUNT];
    for (int i = 0; i < SLOT_COUNT; i++) {
        esp_err_t err = read_slot(partition, i * SLOT_SIZE, rois, COMMIT_MARKER, &slots[i], NULL);
        if (err != ESP_OK) return err;
    }

    int newest = newest_slot(slots, false);
    int keep = newest_slot(slots, true);
    // Protect the last usable reference for this ROI configuration.
    if (keep == -1) keep = newest;
    size_t offset = keep == 0 ? SLOT_SIZE : 0;
    uint32_t sequence = newest == -1 ? 1 : slots[newest].sequence + 1;

    uint8_t header[COMMIT_OFFSET];
    write_u32(header + MAGIC_OFFSET, RECORD_MAGIC);
    write_u32(header + VERSION_OFFSET, RECORD_VERSION);
    write_u32(header + SEQUENCE_OFFSET, sequence);
    write_u16(header + WIDTH_OFFSET, ROI_IMAGE_WIDTH);
    write_u16(header + HEIGHT_OFFSET, ROI_IMAGE_HEIGHT);
    write_u32(header + SIZE_OFFSET, CALIBRATION_IMAGE_SIZE);
    for (int i = 0; i < ROI_COUNT; i++) {
        uint8_t *fields = header + ROIS_OFFSET + i * ROI_BYTES;
        write_u16(fields, rois[i].x);
        write_u16(fields + 2, rois[i].y);
        write_u16(fields + 4, rois[i].width);
        write_u16(fields + 6, rois[i].height);
    }
    write_u32(header + ACQUISITION_ID_OFFSET, reference_profile_id());
    uint32_t crc = esp_rom_crc32_le(0, header, CRC_OFFSET);
    crc = esp_rom_crc32_le(crc, image, CALIBRATION_IMAGE_SIZE);
    write_u32(header + CRC_OFFSET, crc);

    esp_err_t err = esp_partition_erase_range(partition, offset, SLOT_SIZE);
    if (err != ESP_OK) return err;
    err = write_image(partition, offset + IMAGE_OFFSET, image);
    if (err != ESP_OK) return err;
    err = esp_partition_write(partition, offset, header, sizeof(header));
    if (err != ESP_OK) return err;
    err = verify_slot(partition, offset, rois, UINT32_MAX, sequence, crc);
    if (err != ESP_OK) return err;

    uint8_t marker[4];
    write_u32(marker, COMMIT_MARKER);
    err = esp_partition_write(partition, offset + COMMIT_OFFSET, marker, sizeof(marker));
    if (err != ESP_OK) return err;
    return verify_slot(partition, offset, rois, COMMIT_MARKER, sequence, crc);
}
