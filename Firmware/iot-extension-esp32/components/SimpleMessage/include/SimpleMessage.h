#pragma once

#include <cstddef>
#include <string_view>

class SimpleMessage
{
public:
    static constexpr std::size_t MAX_PAYLOAD = 250;

    bool add(const char* key, const char* value);
    bool add(const char* key, int value);
    bool add(const char* key, unsigned int value);
    bool add(const char* key, float value);
    bool add(const char* key, double value);
    bool add(const char* key, bool value);

    bool parse(const char* text);
    bool has(const char* key) const;
    // Returned strings are owned by the object and valid until its next mutation.
    const char* get(const char* key) const;
    const char* text() const { return text_; }
    std::size_t size() const { return size_; }
    bool valid() const { return valid_; }
    void clear();

private:
    bool append(std::string_view key, std::string_view value);
    bool addDecimal(const char* key, double value, int precision);
    const char* find(std::string_view key) const;

    char text_[MAX_PAYLOAD + 1] = {};
    char fields_[MAX_PAYLOAD + 1] = {}; // Each KEY:VALUE ends with NUL.
    std::size_t size_ = 0;
    bool valid_ = true;
};
