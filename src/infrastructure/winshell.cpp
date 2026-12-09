#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <objbase.h>
#include <shlobj.h>
#include <shellapi.h>
#include "winshell.hpp"

namespace winshell {
namespace {
struct ComScope {
    bool uninit = false;
    ComScope() {
        HRESULT hr = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED | COINIT_DISABLE_OLE1DDE);
        uninit = SUCCEEDED(hr);
    }
    ~ComScope() {
        if (uninit) CoUninitialize();
    }
};

std::filesystem::path knownFolder(REFKNOWNFOLDERID id) {
    ComScope com;
    PWSTR p = nullptr;
    std::filesystem::path out;
    if (SUCCEEDED(SHGetKnownFolderPath(id, 0, nullptr, &p)) && p) out = std::filesystem::path(p);
    if (p) CoTaskMemFree(p);
    return out;
}
} // namespace

std::filesystem::path appDataDir() { return knownFolder(FOLDERID_RoamingAppData); }

std::filesystem::path picturesDir() { return knownFolder(FOLDERID_Pictures); }

void openFolder(const std::filesystem::path& dir) {
    std::error_code ec;
    if (!std::filesystem::is_directory(dir, ec)) return;
    ComScope com;
    // the path is passed as the file to open (a directory -> Explorer); no command line is built
    ShellExecuteW(nullptr, L"explore", dir.wstring().c_str(), nullptr, nullptr, SW_SHOWNORMAL);
}

bool resource(int id, const void*& data, size_t& size) {
    HRSRC r = FindResourceW(nullptr, MAKEINTRESOURCEW(id), MAKEINTRESOURCEW(10)); // RT_RCDATA
    if (!r) return false;
    HGLOBAL g = LoadResource(nullptr, r);
    if (!g) return false;
    data = LockResource(g);
    size = SizeofResource(nullptr, r);
    return data && size > 0;
}

void applyDarkTitleBar(void* nativeHandle) {
    if (!nativeHandle) return;
    HWND hwnd = static_cast<HWND>(nativeHandle);
    using DwmSetAttrFn = HRESULT(WINAPI*)(HWND, DWORD, LPCVOID, DWORD);
    static DwmSetAttrFn setAttr = []() -> DwmSetAttrFn {
        HMODULE mod = GetModuleHandleW(L"dwmapi.dll");
        if (!mod) mod = LoadLibraryExW(L"dwmapi.dll", nullptr, LOAD_LIBRARY_SEARCH_SYSTEM32);
        if (!mod) return nullptr;
        FARPROC p = GetProcAddress(mod, "DwmSetWindowAttribute");
        return p ? reinterpret_cast<DwmSetAttrFn>(reinterpret_cast<void*>(p)) : nullptr;
    }();
    if (!setAttr) return;
    const BOOL dark = TRUE;
    // Windows 10 20H1+ / Windows 11 (20), fallback for Windows 10 1903/1909 (19)
    if (FAILED(setAttr(hwnd, 20, &dark, sizeof(dark)))) {
        setAttr(hwnd, 19, &dark, sizeof(dark));
    }
    // Windows 11 (build 22000+): dark space-base caption bar, light text, subtle dark border
    const COLORREF captionCol = RGB(12, 16, 23);
    const COLORREF textCol = RGB(226, 232, 240);
    const COLORREF borderCol = RGB(34, 42, 58);
    setAttr(hwnd, 35, &captionCol, sizeof(captionCol)); // DWMWA_CAPTION_COLOR
    setAttr(hwnd, 36, &textCol, sizeof(textCol));       // DWMWA_TEXT_COLOR
    setAttr(hwnd, 34, &borderCol, sizeof(borderCol));   // DWMWA_BORDER_COLOR
    SetWindowPos(hwnd, nullptr, 0, 0, 0, 0, SWP_NOMOVE | SWP_NOSIZE | SWP_NOZORDER | SWP_NOACTIVATE | SWP_FRAMECHANGED);
}

} // namespace winshell
