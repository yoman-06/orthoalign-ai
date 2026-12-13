#pragma once
#include <string>
#include <sstream>
#include <cstdlib>
#include <cmath>
#include <cstdio>
#include <cstdint>

template<class T> T min(T a, T b) { return a < b ? a : b; }
template<class T> T max(T a, T b) { return a > b ? a : b; }
template<class T> T constrain(T x, T a, T b) { return x < a ? a : (x > b ? b : x); }

class String {
  std::string s;
public:
  String() {}
  String(const char* p) : s(p ? p : "") {}
  String(const std::string& p) : s(p) {}
  void trim() {
    size_t a = s.find_first_not_of(" \t\r\n");
    if (a == std::string::npos) { s.clear(); return; }
    size_t b = s.find_last_not_of(" \t\r\n");
    s = s.substr(a, b - a + 1);
  }
  bool startsWith(const char* p) const { return s.rfind(p, 0) == 0; }
  String substring(unsigned i) const { return i <= s.size() ? String(s.substr(i)) : String(); }
  int toInt() const { return std::atoi(s.c_str()); }
  size_t length() const { return s.size(); }
  const char* c_str() const { return s.c_str(); }
  bool operator==(const char* p) const { return s == p; }
  friend std::ostream& operator<<(std::ostream& o, const String& v) { return o << v.s; }
};

class FakeSerial {
public:
  std::string in, out;
  void begin(long) {}
  int available() { return (int)in.size(); }
  int read() { if (in.empty()) return -1; char c = in[0]; in.erase(0, 1); return (unsigned char)c; }
  String readStringUntil(char term) {
    size_t pos = in.find(term);
    std::string line;
    if (pos == std::string::npos) { line = in; in.clear(); }
    else { line = in.substr(0, pos); in.erase(0, pos + 1); }
    return String(line.c_str());
  }
  template<class T> void print(const T& v) { out += to_s(v); }
  template<class T> void println(const T& v) { out += to_s(v); out += '\n'; }
  void println() { out += '\n'; }
private:
  template<class T> static std::string to_s(const T& v) { std::ostringstream o; o << v; return o.str(); }
};
extern FakeSerial Serial;

void delay(unsigned long);
