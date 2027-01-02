#pragma once

/*
    PlatformDynLib — tiny cross-platform shim over the OS dynamic-loader, shared
    by the GPU device enumeration (GpuDeviceManager), the vendor-plugin factory
    (GpuBackendFactory) and the head-tracker plugin loader (app side).

        Linux:   dlopen / dlsym / readlink("/proc/self/exe")        (libfoo.so)
        macOS:   dlopen / dlsym / _NSGetExecutablePath              (libfoo.dylib)
        Windows: LoadLibraryW / GetProcAddress / GetModuleFileNameW (foo.dll)

    Paths are UTF-8 on every platform. The A functions of Windows take the
    system's code page: under a folder with a name outside it (Greek on a French
    system) neither the GPU plugins nor the webcam tracker were found.

    The GPU consumers never call this on macOS (its GPU path is the in-process
    Metal backend), but the header must compile there for the head tracker —
    it used to be guarded `WFS_GPU_NATIVE && !__APPLE__`, which broke the first
    non-GPU consumer. Dependency-free (no CUDA/HIP SDK headers), so it is now
    unconditional.
*/

#include <string>

#if defined(_WIN32)
 #ifndef WIN32_LEAN_AND_MEAN
  #define WIN32_LEAN_AND_MEAN
 #endif
 #ifndef NOMINMAX
  #define NOMINMAX
 #endif
 #include <windows.h>
#elif defined(__APPLE__)
 #include <dlfcn.h>
 #include <climits>
 #include <mach-o/dyld.h>
 #include <cstdlib>
#else
 #include <dlfcn.h>
 #include <climits>
 #include <unistd.h>
#endif

namespace spatcore::gpu {

namespace wfsdyn
{
#if defined(_WIN32)

    using LibHandle = HMODULE;

    inline std::wstring widened (const std::string& utf8)
    {
        const int n = ::MultiByteToWideChar (CP_UTF8, 0, utf8.data(), (int) utf8.size(), nullptr, 0);
        std::wstring out ((size_t) (n > 0 ? n : 0), L'\0');
        if (n > 0) ::MultiByteToWideChar (CP_UTF8, 0, utf8.data(), (int) utf8.size(), out.data(), n);
        return out;
    }

    inline std::string narrowed (const std::wstring& wide)
    {
        const int n = ::WideCharToMultiByte (CP_UTF8, 0, wide.data(), (int) wide.size(), nullptr, 0, nullptr, nullptr);
        std::string out ((size_t) (n > 0 ? n : 0), '\0');
        if (n > 0) ::WideCharToMultiByte (CP_UTF8, 0, wide.data(), (int) wide.size(), out.data(), n, nullptr, nullptr);
        return out;
    }

    /** Where a module of this process is, in UTF-8; the executable for nullptr. */
    inline std::string modulePath (HMODULE module)
    {
        for (std::wstring buf (MAX_PATH, L'\0'); buf.size() <= 32768; buf.resize (buf.size() * 2))
        {
            const DWORD n = ::GetModuleFileNameW (module, buf.data(), (DWORD) buf.size());
            if (n == 0) return {};
            if (n < buf.size()) return narrowed (buf.substr (0, n));
        }
        return {};
    }

    // The AMD/HIP runtime (amdhip64_*.dll + hiprtc*.dll) is NOT relocatable: a
    // copy loads but then fails device init (hipErrorNoDevice, "no ROCm-capable
    // device is detected") because it locates its ROCm support files relative to
    // its own directory -- a relocated copy can't find them. It must load IN
    // PLACE from the ROCm install, so we do NOT ship it next to the app. Some
    // HIP SDK installers set HIP_PATH (or ROCM_PATH) but do NOT put its bin on
    // PATH (as seen with ROCm 7.1), leaving amdhip64_*.dll unfindable. Add that
    // bin to the process DLL search path once, before the first GPU dlopen, so
    // BOTH the device enumeration (amdhip64) and the plugin's amdhip64/hiprtc
    // imports resolve. No-op when the env is unset (no HIP SDK) -> the vendor
    // simply enumerates no device and the app stays on the CPU path.
    inline void ensureVendorRuntimeSearchPath() noexcept
    {
        static const bool once = [] () noexcept -> bool
        {
            const wchar_t* vars[2] = { L"HIP_PATH", L"ROCM_PATH" };
            wchar_t buf[MAX_PATH];
            for (int i = 0; i < 2; ++i)
            {
                const DWORD n = ::GetEnvironmentVariableW (vars[i], buf, MAX_PATH);
                if (n == 0 || n >= MAX_PATH) continue;
                std::wstring root (buf, n);
                while (! root.empty() && (root.back() == L'\\' || root.back() == L'/')) root.pop_back();
                if (root.empty()) continue;
                ::SetDllDirectoryW ((root + L"\\bin").c_str());   // augments search (keeps app dir/System32/PATH)
                return true;
            }
            return false;
        }();
        (void) once;
    }

    inline LibHandle openLib (const char* name) noexcept
    {
        ensureVendorRuntimeSearchPath();
        return ::LoadLibraryW (widened (name).c_str());
    }

    /** Why the last openLib on this thread gave nothing, in the system's words. */
    inline std::string openError()
    {
        const DWORD code = ::GetLastError();
        wchar_t text[512];
        DWORD n = ::FormatMessageW (FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS, nullptr, code, 0, text, 512, nullptr);
        while (n > 0 && (text[n - 1] == L'\r' || text[n - 1] == L'\n' || text[n - 1] == L' ')) --n;
        return narrowed (std::wstring (text, n)) + " (error " + std::to_string (code) + ")";
    }

    inline void*     sym (LibHandle h, const char* s) noexcept { return (void*) ::GetProcAddress (h, s); }

    /** Directory containing the running executable (no trailing separator), or "". */
    inline std::string exeDir()
    {
        const std::string p = modulePath (nullptr);
        const auto slash = p.find_last_of ("\\/");
        return slash == std::string::npos ? std::string {} : p.substr (0, slash);
    }

    inline const char* libPrefix() noexcept { return ""; }      // foo.dll
    inline const char* libExt()    noexcept { return ".dll"; }

#elif defined(__APPLE__)

    using LibHandle = void*;

    inline LibHandle openLib (const char* name) noexcept { return ::dlopen (name, RTLD_NOW | RTLD_LOCAL); }
    inline std::string openError() { const char* why = ::dlerror(); return why != nullptr ? why : ""; }
    inline void*     sym (LibHandle h, const char* s) noexcept { return ::dlsym (h, s); }

    inline std::string exeDir()
    {
        // _NSGetExecutablePath may return a symlinked/relative path; resolve it.
        char buf[PATH_MAX];
        uint32_t size = sizeof (buf);
        if (::_NSGetExecutablePath (buf, &size) != 0) return {};
        char resolved[PATH_MAX];
        const char* path = ::realpath (buf, resolved) != nullptr ? resolved : buf;
        std::string p (path);
        const auto slash = p.find_last_of ('/');
        return slash == std::string::npos ? std::string {} : p.substr (0, slash);
    }

    inline const char* libPrefix() noexcept { return "lib"; }   // libfoo.dylib
    inline const char* libExt()    noexcept { return ".dylib"; }

#else  // POSIX (Linux)

    using LibHandle = void*;

    inline LibHandle openLib (const char* name) noexcept { return ::dlopen (name, RTLD_NOW | RTLD_LOCAL); }
    inline std::string openError() { const char* why = ::dlerror(); return why != nullptr ? why : ""; }
    inline void*     sym (LibHandle h, const char* s) noexcept { return ::dlsym (h, s); }

    inline std::string exeDir()
    {
        char buf[PATH_MAX];
        const ssize_t n = ::readlink ("/proc/self/exe", buf, sizeof (buf) - 1);
        if (n <= 0) return {};
        buf[n] = '\0';
        std::string p (buf);
        const auto slash = p.find_last_of ('/');
        return slash == std::string::npos ? std::string {} : p.substr (0, slash);
    }

    inline const char* libPrefix() noexcept { return "lib"; }   // libfoo.so
    inline const char* libExt()    noexcept { return ".so"; }

#endif

    /** Our per-vendor plugin file name, e.g. "libwfs_hip.so" / "wfs_cuda.dll". */
    inline std::string pluginName (const char* vendor)
    {
        return (std::string) libPrefix() + "wfs_" + vendor + libExt();
    }
}

} // namespace spatcore::gpu
