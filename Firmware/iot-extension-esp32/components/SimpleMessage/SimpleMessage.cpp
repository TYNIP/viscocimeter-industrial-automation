#include "SimpleMessage.h"

#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

namespace
{
bool readString(const char* text, std::string_view& result)
{
    if (!text) return false;
    for (std::size_t size = 0; size <= SimpleMessage::MAX_PAYLOAD; ++size)
    {
        if (text[size] == '\0')
        {
            result = std::string_view(text, size);
            return true;
        }
    }
    return false;
}

bool validKey(std::string_view key)
{
    if (key.empty()) return false;
    for (char ch : key)
    {
        if (!(ch >= 'A' && ch <= 'Z') && !(ch >= 'a' && ch <= 'z') &&
            !(ch >= '0' && ch <= '9') && ch != '_') return false;
    }
    return true;
}

bool validValue(std::string_view value)
{
    for (unsigned char ch : value)
    {
        if (ch < 0x20 || ch > 0x7e || ch == ':' || ch == ';') return false;
    }
    return true;
}
}

bool SimpleMessage::add(const char* key, const char* value)
{
    std::string_view keyView, valueView;
    if (!valid_ || !readString(key, keyView) || !readString(value, valueView))
        return valid_ = false;
    return append(keyView, valueView);
}

bool SimpleMessage::add(const char* key, int value)
{
    char buffer[std::numeric_limits<int>::digits10 + 3];
    std::snprintf(buffer, sizeof(buffer), "%d", value);
    return add(key, buffer);
}

bool SimpleMessage::add(const char* key, unsigned int value)
{
    char buffer[std::numeric_limits<unsigned int>::digits10 + 2];
    std::snprintf(buffer, sizeof(buffer), "%u", value);
    return add(key, buffer);
}

bool SimpleMessage::add(const char* key, float value)
{
    return addDecimal(key, value, std::numeric_limits<float>::digits10 + 1);
}

bool SimpleMessage::add(const char* key, double value)
{
    return addDecimal(key, value, std::numeric_limits<double>::digits10);
}

bool SimpleMessage::addDecimal(const char* key, double value, int precision)
{
    if (!std::isfinite(value)) return valid_ = false;
    char buffer[32];
    const auto result = std::to_chars(buffer, buffer + sizeof(buffer) - 1, value,
                                      std::chars_format::general, precision);
    if (result.ec != std::errc{}) return valid_ = false;
    *result.ptr = '\0';
    return add(key, buffer);
}

bool SimpleMessage::add(const char* key, bool value)
{
    return add(key, value ? "1" : "0");
}

bool SimpleMessage::append(std::string_view key, std::string_view value)
{
    const std::size_t start = size_ + (size_ != 0);
    const std::size_t end = start + key.size() + 1 + value.size();
    if (end > MAX_PAYLOAD || !validKey(key) || !validValue(value) || find(key))
        return valid_ = false;

    // Copy into the new field before overwriting the previous wire terminator.
    std::memcpy(text_ + start, key.data(), key.size());
    text_[start + key.size()] = ':';
    std::memcpy(text_ + start + key.size() + 1, value.data(), value.size());
    text_[end] = '\0';
    std::memcpy(fields_ + start, text_ + start, end - start + 1);
    if (size_) text_[size_] = ';';
    size_ = end;
    return true;
}

bool SimpleMessage::parse(const char* text)
{
    SimpleMessage parsed;
    std::string_view remaining;
    if (readString(text, remaining))
    {
        while (!remaining.empty())
        {
            const auto separator = remaining.find(';');
            const auto field = remaining.substr(0, separator);
            const auto colon = field.find(':');
            if (colon == field.npos || !parsed.append(field.substr(0, colon), field.substr(colon + 1)))
            {
                parsed.valid_ = false;
                break;
            }
            if (separator == remaining.npos) break;
            remaining.remove_prefix(separator + 1);
            if (remaining.empty()) parsed.valid_ = false;
        }
        if (parsed.valid_)
        {
            *this = parsed;
            return true;
        }
    }
    clear();
    return valid_ = false;
}

const char* SimpleMessage::find(std::string_view key) const
{
    for (std::size_t start = 0; start < size_;)
    {
        const char* field = fields_ + start;
        if (std::strncmp(field, key.data(), key.size()) == 0 && field[key.size()] == ':')
            return field + key.size() + 1;
        start += std::strlen(field) + 1;
    }
    return nullptr;
}

bool SimpleMessage::has(const char* key) const { return get(key) != nullptr; }

const char* SimpleMessage::get(const char* key) const
{
    std::string_view view;
    if (!valid_ || !readString(key, view) || !validKey(view)) return nullptr;
    return find(view);
}

void SimpleMessage::clear()
{
    text_[0] = '\0';
    fields_[0] = '\0';
    size_ = 0;
    valid_ = true;
}
