// cam_probe - 大华 NetSDK 连通性探针
//
// 设计原则：默认**不尝试登录**。大华设备连续登录失败会锁定账号（默认 5 次 / 锁 30 分钟），
// 没有正确密码时绝不去试。默认只做两件无副作用的事：
//   1. 加载 dhnetsdk.dll 并读取 SDK 版本  -> 证明 DLL/lib 链路可用
//   2. 探测 37777 端口是否可连             -> 证明设备侧协议端口可达
// 只有显式传 --login 才会真正登录。

#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>

#include <cstdio>
#include <cstring>
#include <string>

#include <winver.h>

#include "dhnetsdk.h"

#pragma comment(lib, "ws2_32.lib")
#pragma comment(lib, "version.lib")

namespace {

// CLIENT_GetSDKVersion() 的 DWORD 编码没有公开文档，别硬猜 BCD。
// 直接读 dhnetsdk.dll 的文件版本资源，这个是权威的。
std::string DllFileVersion() {
  HMODULE mod = GetModuleHandleA("dhnetsdk.dll");
  if (!mod) return "(模块未加载)";
  char path[MAX_PATH] = {0};
  if (!GetModuleFileNameA(mod, path, MAX_PATH)) return "(取路径失败)";

  DWORD dummy = 0, size = GetFileVersionInfoSizeA(path, &dummy);
  if (!size) return "(无版本资源)";
  std::string buf(size, '\0');
  if (!GetFileVersionInfoA(path, 0, size, buf.data())) return "(读取版本失败)";

  VS_FIXEDFILEINFO* fi = nullptr;
  UINT len = 0;
  if (!VerQueryValueA(buf.data(), "\\", reinterpret_cast<void**>(&fi), &len) || !fi)
    return "(解析版本失败)";

  char out[64];
  std::snprintf(out, sizeof(out), "%u.%u.%u.%u",
                HIWORD(fi->dwFileVersionMS), LOWORD(fi->dwFileVersionMS),
                HIWORD(fi->dwFileVersionLS), LOWORD(fi->dwFileVersionLS));
  return out;
}

void Usage() {
  std::printf(
      "cam_probe - 大华 NetSDK 探针（默认不登录，避免账号锁定）\n\n"
      "用法:\n"
      "  cam_probe.exe [--ip <ip>] [--port <n>] [--timeout <ms>]\n"
      "  cam_probe.exe --ip <ip> --user <u> --pass <p> --login [--snap <out.jpg>]\n\n"
      "选项:\n"
      "  --ip <ip>        设备 IP，默认 192.168.1.107\n"
      "  --port <n>       NetSDK 私有协议端口，默认 37777\n"
      "  --timeout <ms>   TCP 连接超时，默认 2000\n"
      "  --login          真正登录（需要正确的 --user/--pass）\n"
      "  --user <u>       用户名，默认 admin\n"
      "  --pass <p>       密码\n"
      "  --snap <file>    登录后抓一张 JPEG（需要 --login）\n\n"
      "退出码: 0 正常 / 1 参数错 / 2 SDK 初始化失败 / 3 端口不通 / 4 登录失败 / 5 抓图失败\n");
}

bool ConnectTest(const char* ip, int port, int timeout_ms, std::string* why) {
  WSADATA wsa;
  if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
    *why = "WSAStartup 失败";
    return false;
  }
  SOCKET s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
  if (s == INVALID_SOCKET) {
    *why = "socket() 失败";
    WSACleanup();
    return false;
  }
  u_long nb = 1;
  ioctlsocket(s, FIONBIO, &nb);

  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(static_cast<unsigned short>(port));
  if (inet_pton(AF_INET, ip, &addr.sin_addr) != 1) {
    *why = "IP 格式不对";
    closesocket(s);
    WSACleanup();
    return false;
  }
  connect(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));

  fd_set wf, ef;
  FD_ZERO(&wf); FD_SET(s, &wf);
  FD_ZERO(&ef); FD_SET(s, &ef);
  timeval tv{timeout_ms / 1000, (timeout_ms % 1000) * 1000};
  int rc = select(0, nullptr, &wf, &ef, &tv);
  bool ok = false;
  if (rc > 0 && FD_ISSET(s, &wf)) {
    int err = 0;
    int len = sizeof(err);
    getsockopt(s, SOL_SOCKET, SO_ERROR, reinterpret_cast<char*>(&err), &len);
    ok = (err == 0);
    if (!ok) *why = "连接被拒绝: " + std::to_string(err);
  } else {
    *why = (rc == 0) ? "连接超时" : "select 错误";
  }
  closesocket(s);
  WSACleanup();
  return ok;
}

std::string SerialToString(const BYTE* sn, int len) {
  std::string s;
  for (int i = 0; i < len && sn[i] != 0; ++i) {
    unsigned char c = sn[i];
    s.push_back((c >= 32 && c < 127) ? static_cast<char>(c) : '.');
  }
  return s;
}

}  // namespace

int main(int argc, char** argv) {
  // 源码按 UTF-8 编译（/utf-8），控制台也切到 UTF-8 才能正确显示中文与 ✓/✗
  SetConsoleOutputCP(CP_UTF8);

  std::string ip = "192.168.1.107", user = "admin", pass, snap;
  int port = 37777, timeout_ms = 2000;
  bool do_login = false;

  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&](const char* name) -> std::string {
      if (i + 1 >= argc) {
        std::printf("参数 %s 缺少值\n", name);
        std::exit(1);
      }
      return argv[++i];
    };
    if (a == "-h" || a == "--help") { Usage(); return 0; }
    else if (a == "--ip") ip = next("--ip");
    else if (a == "--port") port = std::stoi(next("--port"));
    else if (a == "--timeout") timeout_ms = std::stoi(next("--timeout"));
    else if (a == "--user") user = next("--user");
    else if (a == "--pass") pass = next("--pass");
    else if (a == "--snap") snap = next("--snap");
    else if (a == "--login") do_login = true;
    else { std::printf("未知参数: %s\n", a.c_str()); Usage(); return 1; }
  }

  // ---- 1. DLL + 版本
  DWORD ver = CLIENT_GetSDKVersion();
  std::printf("[1] NetSDK 已加载\n");
  std::printf("    dhnetsdk.dll 文件版本 : %s\n", DllFileVersion().c_str());
  std::printf("    CLIENT_GetSDKVersion  : 0x%08lX （原始值，官方未公开编码规则）\n",
              static_cast<unsigned long>(ver));

  // ---- 2. 端口
  std::printf("[2] 探测 %s:%d ...\n", ip.c_str(), port);
  std::string why;
  if (!ConnectTest(ip.c_str(), port, timeout_ms, &why)) {
    std::printf("    ✗ 不通: %s\n", why.c_str());
    std::printf("    排查: 设备是否上电/同网段；ping %s；端口是否为 %d\n", ip.c_str(), port);
    return 3;
  }
  std::printf("    ✓ 端口可连\n");

  // ---- 3. 初始化
  if (!CLIENT_Init(nullptr, 0)) {
    std::printf("[3] ✗ CLIENT_Init 失败\n");
    return 2;
  }
  std::printf("[3] ✓ CLIENT_Init 成功\n");

  if (!do_login) {
    std::printf("[4] 已跳过登录（未传 --login）。\n"
                "    原因：连续登录失败会锁定账号。拿到正确密码后再加 --login。\n");
    CLIENT_Cleanup();
    std::printf("\n探针结论: DLL 可用、端口可达、SDK 可初始化。\n");
    return 0;
  }

  // ---- 4. 登录
  NET_IN_LOGIN_WITH_HIGHLEVEL_SECURITY in{};
  NET_OUT_LOGIN_WITH_HIGHLEVEL_SECURITY out{};
  in.dwSize = sizeof(in);
  out.dwSize = sizeof(out);
  std::snprintf(in.szIP, sizeof(in.szIP), "%s", ip.c_str());
  in.nPort = port;
  std::snprintf(in.szUserName, sizeof(in.szUserName), "%s", user.c_str());
  std::snprintf(in.szPassword, sizeof(in.szPassword), "%s", pass.c_str());
  in.emSpecCap = EM_LOGIN_SPEC_CAP_TCP;
  in.nClientType = 3;  // Windows

  LLONG handle = CLIENT_LoginWithHighLevelSecurity(&in, &out);
  if (handle == 0 || out.nError != 0) {
    std::printf("[4] ✗ 登录失败: 句柄=%lld  错误码=%d  剩余尝试次数=%d  解锁剩余=%d s\n",
                static_cast<long long>(handle), out.nError,
                static_cast<int>(out.stuDeviceInfo.byLeftLogTimes),
                out.stuDeviceInfo.nLockLeftTime);
    CLIENT_Cleanup();
    return 4;
  }
  std::printf("[4] ✓ 登录成功\n");
  std::printf("    序列号   : %s\n",
              SerialToString(out.stuDeviceInfo.sSerialNumber, DH_SERIALNO_LEN).c_str());
  std::printf("    设备类型 : %d (枚举 NET_DEVICE_TYPE)\n", out.stuDeviceInfo.nDVRType);
  std::printf("    通道数   : %d\n", out.stuDeviceInfo.nChanNum);
  std::printf("    报警输入 : %d   报警输出: %d\n",
              out.stuDeviceInfo.nAlarmInPortNum, out.stuDeviceInfo.nAlarmOutPortNum);

  // ---- 5. 抓图
  if (!snap.empty()) {
    LLONG real = CLIENT_RealPlayEx(handle, 0, nullptr, DH_RType_Realplay);
    if (real == 0) {
      std::printf("[5] ✗ 实时预览句柄创建失败\n");
      CLIENT_Logout(handle);
      CLIENT_Cleanup();
      return 5;
    }
    Sleep(1500);  // 等首帧
    BOOL ok = CLIENT_CapturePictureEx(real, snap.c_str(), NET_CAPTURE_JPEG);
    CLIENT_StopRealPlayEx(real);
    if (!ok) {
      std::printf("[5] ✗ 抓图失败\n");
      CLIENT_Logout(handle);
      CLIENT_Cleanup();
      return 5;
    }
    std::printf("[5] ✓ 已保存 %s\n", snap.c_str());
  }

  CLIENT_Logout(handle);
  CLIENT_Cleanup();
  std::printf("\n探针结论: 全链路正常。\n");
  return 0;
}
