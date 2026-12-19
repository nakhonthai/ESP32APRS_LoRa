#pragma once
#include <map>
#include <string>
#include <cstring>

constexpr bool FILE_READ = false, FILE_WRITE = true;
struct File
{
    std::string *data;
    size_t pos = 0;
    size_t limit = std::string::npos;
    explicit operator bool() const { return data != nullptr; }
    size_t size() const { return data->size(); }
    size_t available() const { return size() - pos; }
    void seek(size_t offset) { pos = offset; }
    size_t read(uint8_t *out, size_t n)
    {
        n = std::min(n, available());
        memcpy(out, data->data() + pos, n);
        pos += n;
        return n;
    }
    int read() { return available() ? (unsigned char)(*data)[pos++] : -1; }
    size_t readBytes(char *out, size_t n) { return read((uint8_t *)out, n); }
    size_t write(const uint8_t *src, size_t n)
    {
        n = std::min(n, limit - size());
        data->append((const char *)src, n);
        return n;
    }
    size_t write(uint8_t c) { return write(&c, 1); }
    void flush() {}
    void close() {}
};

namespace fs {
struct LITTLEFSFS
{
    std::map<std::string, std::string> files;
    size_t limit = std::string::npos;
    bool failRename = false;
    bool exists(const char *name) { return files.count(name); }
    File open(const char *name, bool writing = false)
    {
        if (!writing && !exists(name)) return {nullptr};
        if (writing) files[name].clear();
        return {&files[name], 0, limit};
    }
    bool remove(const char *name) { return files.erase(name); }
    bool rename(const char *from, const char *to)
    {
        if (failRename || !exists(from)) return false;
        files[to] = files.at(from);
        return remove(from);
    }
};
}
