#pragma once
#include <Arduino.h>

class UDP_buffer_t
{
public:
    static constexpr size_t MaxSize = 1460;

    UDP_buffer_t()
    {
        clear();
    }

    // -------------------------------------------------
    // Core Control


    void clear()
    {
        memset(buffer, 0, MaxSize);
        write_pos = 0;
        read_pos  = 0;
        last_OK   = true;
    }

    void seek(size_t pos)
    {
        read_pos = (pos > write_pos) ? write_pos : pos;
    }

    size_t size() const      { return write_pos; }
    size_t remaining() const { return write_pos - read_pos; }

    const uint8_t* data() const { return buffer; }

    bool last_op_OK() const { return last_OK; }

    // -------------------------------------------------
    // Raw Write


    bool put_raw(const void* src, size_t len)
    {
        if (write_pos + len > MaxSize)
        {
            last_OK = false;
            return false;
        }

        memcpy(&buffer[write_pos], src, len);
        write_pos += len;
        last_OK = true;
        return true;
    }

    // -------------------------------------------------
    // Raw Read


    bool get_raw(void* dst, size_t len)
    {
        if (read_pos + len > write_pos)
        {
            last_OK = false;
            return false;
        }

        memcpy(dst, &buffer[read_pos], len);
        read_pos += len;
        last_OK = true;
        return true;
    }

    // -------------------------------------------------
    // POD Put

    template<typename T>
    bool put(const T& value)
    {
        return put_raw(&value, sizeof(T));
    }

    // -------------------------------------------------
    // POD Get (returns value directly)

    template<typename T>
    T get()
    {
        T value{};
        if (!get_raw(&value, sizeof(T)))
        {
            // return zero-initialized on failure
            return T{};
        }
        return value;
    }

    // -------------------------------------------------
    // Peek

    uint8_t peek_byte()
    {
        if (read_pos >= write_pos) {
            last_OK = false;
            return 0;
        }

        last_OK = true;
        return buffer[read_pos];
    }

    // -------------------------------------------------
    // Length-prefixed string

    uint16_t get_string(char* out, uint16_t maxLen)
    {
        uint16_t len = get<uint16_t>();

        if (!last_OK)
            return 0;

        if (len > maxLen || read_pos + len > write_pos) {
            last_OK = false;
            return 0;
        }

        memcpy(out, &buffer[read_pos], len);
        read_pos += len;

        last_OK = true;
        return len;
    }

    bool put_string(const char* str, uint16_t len)
    {
        if (!put<uint16_t>(len))
            return false;

        return put_raw(str, len);
    }

    

private:

    uint8_t buffer[MaxSize];
    size_t write_pos;
    size_t read_pos;
    bool last_OK;
};


/*
Example:

UDP_buffer_t buf;

buf.put<uint8_t>(42);
buf.put<int32_t>(1234);
buf.put<float>(3.14f);

buf.seek(0);

uint8_t b = buf.get<uint8_t>();
int32_t i = buf.get<int32_t>();
float f  = buf.get<float>();

if (!buf.last_op_OK())
{
    // handle underflow
}

*/