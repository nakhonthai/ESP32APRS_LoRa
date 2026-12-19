// Exercise the POST branches with their real configuration array bounds.
#include <algorithm>
#include <cassert>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <string>

struct String : std::string {
    using std::string::string;
    void trim()
    {
        erase(0, find_first_not_of(' '));
        erase(find_last_not_of(' ') + 1);
    }
    void toUpperCase()
    {
        for (char &c : *this)
            c = std::toupper(static_cast<unsigned char>(c));
    }
};
struct Request {
    String name, value;
    String argName(int) const { return name; }
    String arg(int) const { return value; }
};

template<size_t N, class Apply>
void check(const char *field, char (&target)[N], const char *key, Apply apply)
{
    assert(N == 10);
    const bool call = !strcmp(key, "myCall");
    Request request{key, call ? "  hs5tqa  " : "  Wx Tower  "};
    apply(&request);
    assert(!strcmp(target, call ? "HS5TQA" : "Wx Tower"));
    request.value = "";
    apply(&request);
    assert(!strcmp(target, call ? "HS5TQA" : ""));
    memset(target, 'X', N);
    request.value = "AbcDef123";
    apply(&request);
    assert(target[N - 1] == 0 && !strcmp(target, call ? "ABCDEF123" : "AbcDef123"));
    memset(target, 'X', N);
    request.value = "ZyX9876543";
    apply(&request);
    assert(target[N - 1] == 0 && !strcmp(target, call ? "ZYX987654" : "ZyX987654"));
    printf("%s passed\n", field);
}

int main()
{
#include "fields.inc"
}
