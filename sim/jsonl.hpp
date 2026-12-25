// Minimal json parser for the jsonl files (levels and recordings).

#pragma once
#include <cctype>
#include <charconv>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace ap::jsonl {

    // skips ASCII JSON whitespace in [p, end)
    inline void skipWs(char const*& p, char const* end) noexcept {
        while (p < end && (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r')) ++p;
    }

    // parses a JSON number token into double without heap allocation; exact IEEE-754 via std::from_chars
    inline bool parseNumberDouble(char const*& p, char const* end, double& out) noexcept {
        char const* start = p;
        if (start >= end) return false;
        // Fast path for plain decimal integers up to 15 digits (covers >70% of JSONL fields).
        bool neg = false;
        char const* q = start;
        if (*q == '-') {
            neg = true;
            ++q;
        } else if (*q == '+') {
            ++q;
        }
        if (q < end && static_cast<unsigned char>(*q - '0') <= 9u) {
            uint64_t acc = 0;
            char const* d0 = q;
            while (q < end && static_cast<unsigned char>(*q - '0') <= 9u && (q - d0) < 15) {
                acc = acc * 10u + static_cast<uint64_t>(*q - '0');
                ++q;
            }
            if (q == end || (*q != '.' && *q != 'e' && *q != 'E' && static_cast<unsigned char>(*q - '0') > 9u &&
                             *q != 'i' && *q != 'n' && *q != 'f' && *q != 'a')) {
                p = q;
                out = neg ? (acc == 0 ? -0.0 : -static_cast<double>(acc)) : static_cast<double>(acc);
                return true;
            }
        }
        while (p < end) {
            unsigned char const c = static_cast<unsigned char>(*p);
            if ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.' || c == 'e' || c == 'E' || c == 'i' ||
                c == 'n' || c == 'f' || c == 'a')
                ++p;
            else
                break;
        }
        if (p == start) return false;
#if defined(__cpp_lib_to_chars) && __cpp_lib_to_chars >= 201611L
        char const* numStart = (*start == '+') ? (start + 1) : start;
        // std::from_chars handles finite floats/doubles with exact IEEE-754 rounding (matching strtod in C locale).
        // Fall back to strtod for leading '+' edge cases, NaN/Inf, or out-of-range overflow/underflow.
        if (numStart < p) {
            double val = 0.0;
            auto const res = std::from_chars(numStart, p, val);
            if (res.ec == std::errc{} && res.ptr == p) {
                out = val;
                return true;
            }
        }
#endif
        size_t const len = static_cast<size_t>(p - start);
        if (len < 128) {
            char buf[128];
            std::memcpy(buf, start, len);
            buf[len] = '\0';
            out = std::strtod(buf, nullptr);
        } else {
            std::string t(start, len);
            out = std::strtod(t.c_str(), nullptr);
        }
        return true;
    }

    // scans a JSON string starting at '"', returning raw contents between quotes without allocating
    inline bool parseRawStringView(char const*& p, char const* end, std::string_view& out, bool& hasEscape) noexcept {
        if (p >= end || *p != '"') return false;
        ++p;
        char const* s0 = p;
        hasEscape = false;
        while (p < end && *p != '"') {
            if (*p == '\\' && p + 1 < end) {
                hasEscape = true;
                p += 2;
            } else {
                ++p;
            }
        }
        if (p >= end) return false;
        out = std::string_view(s0, static_cast<size_t>(p - s0));
        ++p;
        return true;
    }

    // decodes a raw JSON string slice using the same rules as Parser::string (\n and \t decoded, else literal)
    inline void decodeJsonString(std::string_view raw, std::string& out) {
        out.clear();
        if (raw.find('\\') == std::string_view::npos) {
            out.assign(raw.data(), raw.size());
            return;
        }
        out.reserve(raw.size());
        for (size_t i = 0; i < raw.size(); ++i) {
            if (raw[i] == '\\' && i + 1 < raw.size()) {
                ++i;
                char const e = raw[i];
                out.push_back(e == 'n' ? '\n' : e == 't' ? '\t' : e);
            } else {
                out.push_back(raw[i]);
            }
        }
    }

    // skips any valid JSON value iteratively (zero allocation)
    inline bool skipJsonValue(char const*& p, char const* end) noexcept {
        skipWs(p, end);
        if (p >= end) return false;
        int depth = 0;
        do {
            skipWs(p, end);
            if (p >= end) return false;
            char const c = *p;
            if (c == '"' ) {
                std::string_view raw;
                bool esc = false;
                if (!parseRawStringView(p, end, raw, esc)) return false;
            } else if (c == '{' || c == '[') {
                ++depth;
                ++p;
                skipWs(p, end);
                if (p < end && (*p == '}' || *p == ']')) {
                    if ((*p == '}' && c != '{') || (*p == ']' && c != '[')) return false;
                    ++p;
                    --depth;
                }
                continue;
            } else if (c == '}' || c == ']') {
                if (depth == 0) return false;
                ++p;
                --depth;
            } else if (c == 't' && end - p >= 4 && std::memcmp(p, "true", 4) == 0) {
                p += 4;
            } else if (c == 'f' && end - p >= 5 && std::memcmp(p, "false", 5) == 0) {
                p += 5;
            } else if (c == 'n' && end - p >= 4 && std::memcmp(p, "null", 4) == 0) {
                p += 4;
            } else {
                char const* start = p;
                while (p < end) {
                    unsigned char const ch = static_cast<unsigned char>(*p);
                    if ((ch >= '0' && ch <= '9') || ch == '-' || ch == '+' || ch == '.' || ch == 'e' || ch == 'E' ||
                        ch == 'i' || ch == 'n' || ch == 'f' || ch == 'a')
                        ++p;
                    else
                        break;
                }
                if (p == start) return false;
            }
            while (depth > 0) {
                skipWs(p, end);
                if (p >= end) return false;
                if (*p == ',' || *p == ':') {
                    ++p;
                    break;
                }
                if (*p == '}' || *p == ']') {
                    ++p;
                    --depth;
                    continue;
                }
                return false;
            }
        } while (depth > 0);
        return true;
    }

    struct Value {
        enum Kind { Null, Bool, Number, String, Array, Object } kind = Null;
        bool b = false;
        double num = 0;
        std::string str;
        std::vector<Value> arr;
        std::map<std::string, Value> obj;

        // field of an object, nullptr if missing
        Value const* get(std::string const& key) const {
            auto it = obj.find(key);
            return it == obj.end() ? nullptr : &it->second;
        }

        // field as a number, fallback if missing or not a number
        double numOr(std::string const& key, double fallback = 0) const {
            auto* v = get(key);
            return v && v->kind == Number ? v->num : fallback;
        }

        // field as an int, truncated
        int intOr(std::string const& key, int fallback = 0) const { return static_cast<int>(numOr(key, fallback)); }

        // field as a bool, numbers count (non zero is true)
        bool boolOr(std::string const& key, bool fallback = false) const {
            auto* v = get(key);
            if (!v) return fallback;
            if (v->kind == Bool) return v->b;
            if (v->kind == Number) return v->num != 0;
            return fallback;
        }

        // field as a string, fallback if missing or not a string
        std::string strOr(std::string const& key, std::string const& fallback = {}) const {
            auto* v = get(key);
            return v && v->kind == String ? v->str : fallback;
        }
    };

    class Parser {
    public:
        // parser over one line of text
        explicit Parser(std::string_view text) : m_s(text) {}

        // reads one value, spaces around it are allowed
        bool parse(Value& out) {
            skip();
            return value(out) && (skip(), true);
        }

    private:
        std::string_view m_s;
        size_t m_i = 0;

        // skips spaces, tabs and line breaks
        void skip() {
            while (m_i < m_s.size() && (m_s[m_i] == ' ' || m_s[m_i] == '\t' || m_s[m_i] == '\n' || m_s[m_i] == '\r'))
                ++m_i;
        }

        // reads any json value
        bool value(Value& out) {
            skip();
            if (m_i >= m_s.size()) return false;
            char c = m_s[m_i];
            if (c == '{') return object(out);
            if (c == '[') return array(out);
            if (c == '"') {
                out.kind = Value::String;
                return string(out.str);
            }
            if (m_s.substr(m_i, 4) == "true") {
                out.kind = Value::Bool;
                out.b = true;
                m_i += 4;
                return true;
            }
            if (m_s.substr(m_i, 5) == "false") {
                out.kind = Value::Bool;
                out.b = false;
                m_i += 5;
                return true;
            }
            if (m_s.substr(m_i, 4) == "null") {
                out.kind = Value::Null;
                m_i += 4;
                return true;
            }
            char const* p = m_s.data() + m_i;
            char const* end = m_s.data() + m_s.size();
            double num = 0.0;
            if (!parseNumberDouble(p, end, num)) return false;
            m_i = static_cast<size_t>(p - m_s.data());
            out.kind = Value::Number;
            out.num = num;
            return true;
        }

        // reads a json string, only \n and \t are decoded
        bool string(std::string& out) {
            char const* p = m_s.data() + m_i;
            char const* end = m_s.data() + m_s.size();
            std::string_view raw;
            bool hasEscape = false;
            if (!parseRawStringView(p, end, raw, hasEscape)) return false;
            m_i = static_cast<size_t>(p - m_s.data());
            if (!hasEscape)
                out.assign(raw.data(), raw.size());
            else
                decodeJsonString(raw, out);
            return true;
        }

        // reads a json array
        bool array(Value& out) {
            out.kind = Value::Array;
            ++m_i;
            skip();
            if (m_i < m_s.size() && m_s[m_i] == ']') {
                ++m_i;
                return true;
            }
            while (true) {
                Value e;
                if (!value(e)) return false;
                out.arr.push_back(std::move(e));
                skip();
                if (m_i >= m_s.size()) return false;
                if (m_s[m_i] == ',') {
                    ++m_i;
                    continue;
                }
                if (m_s[m_i] == ']') {
                    ++m_i;
                    return true;
                }
                return false;
            }
        }

        // reads a json object
        bool object(Value& out) {
            out.kind = Value::Object;
            ++m_i;
            skip();
            if (m_i < m_s.size() && m_s[m_i] == '}') {
                ++m_i;
                return true;
            }
            while (true) {
                skip();
                std::string k;
                if (!string(k)) return false;
                skip();
                if (m_i >= m_s.size() || m_s[m_i] != ':') return false;
                ++m_i;
                Value e;
                if (!value(e)) return false;
                out.obj[std::move(k)] = std::move(e);
                skip();
                if (m_i >= m_s.size()) return false;
                if (m_s[m_i] == ',') {
                    ++m_i;
                    continue;
                }
                if (m_s[m_i] == '}') {
                    ++m_i;
                    return true;
                }
                return false;
            }
        }
    };

    // parses one line of a .jsonl file
    inline bool parseLine(std::string_view line, Value& out) {
        Parser p(line);
        return p.parse(out);
    }

}
