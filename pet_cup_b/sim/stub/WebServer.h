#pragma once
#include <functional>
#include <map>
#include "Arduino.h"

enum HTTPMethod { HTTP_GET, HTTP_POST };

// Minimal WebServer: routes are invoked directly by the test via call().
class WebServer {
 public:
  explicit WebServer(int) {}
  std::map<std::string, std::function<void()>> routes;
  std::map<std::string, std::string> args;
  int lastCode = 0;
  std::string lastBody;
  void on(const char* path, HTTPMethod, std::function<void()> h) { routes[path] = h; }
  void onNotFound(std::function<void()>) {}
  void begin() {}
  void handleClient() {}
  bool hasArg(const char* k) { return args.count(k) > 0; }
  String arg(const char* k) { return args.count(k) ? String(args[k]) : String(""); }
  void sendHeader(const char*, const char*) {}
  void send(int code, const char*, const String& body) { lastCode = code; lastBody = body.s; }
  void send_P(int code, const char*, const char* body) { lastCode = code; lastBody = body; }
  int call(const std::string& path, std::map<std::string, std::string> a = {}) {
    args = a;
    lastCode = 0;
    routes[path]();
    return lastCode;
  }
};
