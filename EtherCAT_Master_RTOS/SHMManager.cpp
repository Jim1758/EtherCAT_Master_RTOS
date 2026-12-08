#include "PositionPidService.h"
#include "SHMManager.h"
#include "NCHoldTelemetry.h"
#include "NCMacroView.h"
#include "NCMacroWatchWire.h"
#include "PLCStatusExtension.h"
#include "PlcMonitorWire.h"
#include "HmiOperatorRequestWire.h"
#include "MacroEngine.h"
#include "HmiCoordinateSetupWire.h"
#include "HmiWcsWire.h"
#include "HmiHandJogWire.h"
#include "HmiMdiWire.h"
#include "HmiNcLoadWire.h"
#include "HmiElectrodeWire.h"
#include "HmiMeasureWire.h"
#include "PLCManager.h"
#include "NCMachiningTelemetry.h"
#include "NCExecutionRecordRuntime.inl"
#include "PositionAutoTuneJob.h"
#include "EDMProcessTuningService.h"

#include "EtherCatSmDiagContract.h"
#include "EtherCatFmmuDiagContract.h"
#include "EtherCatWatchdogDiagContract.h"
#include "EtherCatDcQualificationDiagContract.h"
#include "EtherCatDcV1aDiagContract.h"
#include "EtherCatRxCorrelationDiagContract.h"
#include "EtherCatRxForensicsDiagContract.h"

#include "GlobalConfig.h"

#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <locale>
#include <sstream>

namespace
{
    template<class Page>
    void OpenOperatorPage(const std::wstring& name, HANDLE& handle, Page*& page, std::uint64_t Page::* bootField)
    {
        if (page) return;
        void* location = nullptr;
        handle = RtCreateSharedMemory(PAGE_READWRITE, 0, sizeof(Page), name.c_str(), &location);
        SHARED_MEMORY_INFO info{};
        LARGE_INTEGER ticks{};
        if (!handle || !location || (reinterpret_cast<std::uintptr_t>(location) & (alignof(Page) - 1U)) ||
            !RtQuerySharedMemory(handle, &info) || info.dwSize < sizeof(Page) ||
            !RtQueryPerformanceCounter(&ticks) || ticks.QuadPart <= 0)
        {
            if (handle) RtCloseHandle(handle);
            handle = NULL;
            return;
        }
        page = static_cast<Page*>(location);
        InterlockedExchange(reinterpret_cast<volatile LONG*>(&page->magic), 0);
        const auto previousBoot = page->*bootField;
        auto boot = static_cast<std::uint64_t>(ticks.QuadPart);
        if (boot == previousBoot) ++boot;
        std::memset(static_cast<void*>(page), 0, sizeof(Page));
        page->bytes = static_cast<std::uint32_t>(sizeof(Page));
        page->*bootField = boot;
    }

    template<class Page>
    void CloseOperatorPage(HANDLE& handle, Page*& page)
    {
        if (page) InterlockedExchange(reinterpret_cast<volatile LONG*>(&page->magic), 0);
        page = nullptr;
        if (handle) { RtCloseHandle(handle); handle = NULL; }
    }
}

namespace HmiNavigationMode
{
    static HANDLE handle = NULL;
    static Page* page = nullptr;
    static void Open(const std::wstring& base) { OpenOperatorPage(base + L".HMI_NAV_MODE_V1", handle, page, &Page::boot); }
    static void Close() { CloseOperatorPage(handle, page); }
    Page* Get() noexcept { return page; }
}

namespace HmiPlcEdit
{
    static HANDLE handle = NULL;
    static Page* page = nullptr;
    static void Open(const std::wstring& base) { OpenOperatorPage(base + L".HMI_PLC_EDIT_V1", handle, page, &Page::boot); }
    static void Close() { CloseOperatorPage(handle, page); }
    Page* Get() noexcept { return page; }
}

namespace HmiMacroEdit
{
    namespace
    {
        constexpr std::size_t MaxPermissionBytes = 32768U;
        struct Permission
        {
            bool allowed = false;
            double lower = 0.0;
            double upper = 0.0;
        };
        static HANDLE handle = NULL;
        static Page* page = nullptr;
        static std::array<Permission, MAX_GLOBAL_VARS + 1> permissions{};

        template<class T>
        bool ParsePermissionValue(const std::string& token, T& result)
        {
            std::istringstream number(token);
            number.imbue(std::locale::classic());
            return ((number >> result) && number.peek() == std::char_traits<char>::eof());
        }

        bool ReadPermissions(std::istream& file)
        {
            std::array<char, MaxPermissionBytes + 1U> bytes{};
            file.read(bytes.data(), static_cast<std::streamsize>(bytes.size()));
            const auto length = static_cast<std::size_t>(file.gcount());
            if (file.bad() || length > MaxPermissionBytes) return false;
            std::istringstream lines(std::string(bytes.data(), length));
            std::string line;
            while (std::getline(lines, line))
            {
                if (!lines.eof() && !line.empty() && line.back() == '\r') line.pop_back();
                for (unsigned char ch : line)
                    if (ch != '\t' && (ch < 32U || ch > 126U)) return false;
                const auto first = line.find_first_not_of(" \t");
                if (first == std::string::npos || line[first] == '#') continue;
                std::istringstream fields(line);
                fields.imbue(std::locale::classic());
                std::string indexText, lowerText, upperText, extra;
                if (!(fields >> indexText >> lowerText >> upperText) || (fields >> extra)) return false;
                int index = 0;
                Permission limit{};
                if (!ParsePermissionValue(indexText, index) || !MacroVariableRules::IsValidIndex('@', index) ||
                    index == static_cast<int>(VoltageTelemetryIndex) || permissions[index].allowed ||
                    !ParsePermissionValue(lowerText, limit.lower) || !ParsePermissionValue(upperText, limit.upper) ||
                    !std::isfinite(limit.lower) || !std::isfinite(limit.upper) || limit.lower > limit.upper)
                    return false;
                limit.allowed = true;
                permissions[index] = limit;
            }
            return true;
        }
    }

    static void Open(const std::wstring& base)
    {
        if (page) return;
        const auto name = base + L".HMI_MACRO_EDIT_V1";
        OpenOperatorPage(name, handle, page, &Page::boot);
        if (!page) return;

        // Read the policy during shared memory initialization, before starting NC tasks.
        std::ifstream file(GlobalConfig::GetInstance().ParameterDir + "HmiMacroWritePermissions.txt",
            std::ios::binary);
        if (file && !ReadPermissions(file))
        {
            permissions.fill(Permission{});
            DEBUG_PRINT("[HMI-MACRO-EDIT] Invalid permission file. Operator writes are disabled.\n");
        }
    }

    static void Close()
    {
        CloseOperatorPage(handle, page);
        permissions.fill(Permission{});
    }

    Page* Get() noexcept { return page; }

    bool IsAllowed(std::uint32_t index, double desired) noexcept
    {
        if (index == 0U || index >= permissions.size() || index == VoltageTelemetryIndex || !std::isfinite(desired))
            return false;
        const auto& limit = permissions[index];
        return limit.allowed && desired >= limit.lower && desired <= limit.upper;
    }
}

namespace PlcMonitorPage
{
    static HANDLE handle = NULL;
    static Page* page = nullptr;
    static void Open(const std::wstring& base)
    {
        OpenOperatorPage(base + L".PLC_MON_V1", handle, page, &Page::bootId);
        if (page) page->version = Version;
    }
    static void Close() { CloseOperatorPage(handle, page); }

    void Publish(const PLCManager& plc)
    {
        if (!page) return;
        auto* sequence = reinterpret_cast<volatile LONG*>(&page->sequence);
        auto* requestedStart = reinterpret_cast<volatile LONG*>(&page->requestedVarStart);
        const auto start = static_cast<std::uint32_t>(InterlockedCompareExchange(requestedStart, 0, 0));
        const auto writing = (page->sequence + 1U) | 1U;
        InterlockedExchange(sequence, static_cast<LONG>(writing));
        MemoryBarrier();
        plc.ExportPlcMonitorPage(*page, start);
        page->magic = Magic;
        MemoryBarrier();
        const auto complete = writing + 1U;
        InterlockedExchange(sequence, static_cast<LONG>(complete ? complete : 2U));
    }
}

namespace NCMacroView {
    static HANDLE handle = NULL;
    static Page* page = nullptr;
    Page* Get() noexcept { return page; }

    static void Open(const std::wstring& base) {
        if (page) return;
        void* location = nullptr;
        handle = RtCreateSharedMemory(PAGE_READWRITE, 0, sizeof(Page), (base + L".NC_MACRO_V1").c_str(), &location);
        if (!handle || !location) {
            if (handle) RtCloseHandle(handle);
            handle = NULL;
            DEBUG_PRINT("[NC-MACRO] Cannot create scoped macro view.\n");
            return;
        }
        page = static_cast<Page*>(location);
        auto seq = reinterpret_cast<volatile LONG*>(&page->sequence);
        const auto writing = (page->sequence + 1U) | 1U;
        InterlockedExchange(seq, static_cast<LONG>(writing));
        MemoryBarrier();
        LARGE_INTEGER ticks{};
        RtQueryPerformanceCounter(&ticks);
        auto generation = static_cast<std::uint64_t>(ticks.QuadPart);
        if (!generation || generation == page->session) generation = page->session + 1ULL;
        std::memset(reinterpret_cast<char*>(page) + 4, 0, sizeof(Page) - 4);
        page->session = generation ? generation : 1ULL;
        page->size = sizeof(Page);
        MemoryBarrier();
        InterlockedExchange(seq, static_cast<LONG>(writing + 1U));
    }

    static void Close() {
        if (page) InterlockedExchange(reinterpret_cast<volatile LONG*>(&page->magic), 0);
        page = nullptr;
        if (handle) { RtCloseHandle(handle); handle = NULL; }
    }
}

namespace NCMacroWatch {
    static HANDLE handle = NULL;
    static Page* page = nullptr;
    Page* Get() noexcept { return page; }

    static void Open(const std::wstring& base)
    {
        if (page) return;
        void* location = nullptr;
        handle = RtCreateSharedMemory(PAGE_READWRITE, 0, sizeof(Page),
            (base + L".NC_MACRO_WATCH_V1").c_str(), &location);
        SHARED_MEMORY_INFO info{};
        if (!handle || !location || (reinterpret_cast<std::uintptr_t>(location) & (alignof(Page) - 1U)) ||
            !RtQuerySharedMemory(handle, &info) || info.dwSize < sizeof(Page))
        {
            if (handle) RtCloseHandle(handle);
            handle = NULL;
            RtPrintf("[NC-MACRO-WATCH] status=MAPPING_FAILED page=NC_MACRO_WATCH_V1 bytes=%u\n",
                static_cast<unsigned>(sizeof(Page)));
            return;
        }

        page = static_cast<Page*>(location);
        auto* sequence = reinterpret_cast<volatile LONG*>(&page->sequence);
        const auto writing = (page->sequence + 1U) | 1U;
        InterlockedExchange(sequence, static_cast<LONG>(writing));
        MemoryBarrier();
        const auto previousSession = page->session;
        LARGE_INTEGER ticks{};
        RtQueryPerformanceCounter(&ticks);
        auto session = static_cast<std::uint64_t>(ticks.QuadPart);
        if (!session || session == previousSession) session = previousSession + 1ULL;
        // Magic remains zero until the first complete publication from the NC owner.
        std::memset(reinterpret_cast<char*>(page) + sizeof(page->sequence), 0,
            sizeof(Page) - sizeof(page->sequence));
        page->session = session ? session : 1ULL;
        page->size = sizeof(Page);
        MemoryBarrier();
        InterlockedExchange(sequence, static_cast<LONG>(writing + 1U));
    }

    static void Close()
    {
        if (page) InterlockedExchange(reinterpret_cast<volatile LONG*>(&page->magic), 0);
        page = nullptr;
        if (handle) { RtCloseHandle(handle); handle = NULL; }
    }
}


namespace PlcExtensionPage
{
    namespace
    {
        HANDLE handle = NULL;
        Page* page = nullptr;

        std::uint32_t BeginWrite() noexcept
        {
            const std::uint32_t writing = (page->sequence + 1U) | 1U;
            InterlockedExchange(reinterpret_cast<volatile LONG*>(&page->sequence), static_cast<LONG>(writing));
            MemoryBarrier();
            return writing;
        }

        void EndWrite(std::uint32_t writing) noexcept
        {
            const std::uint32_t completed = writing + 1U;
            MemoryBarrier();
            InterlockedExchange(reinterpret_cast<volatile LONG*>(&page->sequence),
                static_cast<LONG>(completed != 0U ? completed : 2U));
        }

        void Open(const std::wstring& base)
        {
            if (page != nullptr) return;

            void* location = nullptr;
            handle = RtCreateSharedMemory(PAGE_READWRITE, 0, sizeof(Page),
                (base + L".PLC_EXT_V1").c_str(), &location);
            if (handle == NULL || location == nullptr)
            {
                if (handle != NULL) RtCloseHandle(handle);
                handle = NULL;
                DEBUG_PRINT("[PLC-EXT] Cannot create PLC extended status mapping.\n");
                return;
            }

            page = static_cast<Page*>(location);
            const std::uint32_t writing = BeginWrite();
            LARGE_INTEGER ticks{};
            RtQueryPerformanceCounter(&ticks);
            auto boot = static_cast<std::uint64_t>(ticks.QuadPart);
            if (boot == 0U || boot == page->bootId) boot = page->bootId + 1U;

            auto* bytes = reinterpret_cast<unsigned char*>(page);
            constexpr std::size_t sequenceOffset = offsetof(Page, sequence);
            constexpr std::size_t payloadStart = sequenceOffset + sizeof(Page::sequence);
            std::memset(bytes, 0, sequenceOffset);
            std::memset(bytes + payloadStart, 0, sizeof(Page) - payloadStart);
            page->bootId = boot != 0U ? boot : 1U;
            page->version = Version;
            page->bytes = sizeof(Page);
            page->capabilities = AlarmCapability | DoubleCapability;
            EndWrite(writing);
        }

        void Close()
        {
            if (page != nullptr)
            {
                const std::uint32_t writing = BeginWrite();
                page->magic = 0;
                EndWrite(writing);
            }
            page = nullptr;
            if (handle != NULL) RtCloseHandle(handle);
            handle = NULL;
        }
    }

    void Publish(const PLCManager& plc)
    {
        if (page == nullptr) return;

        const std::uint32_t writing = BeginWrite();
        plc.ExportPlcExtension(*page);
        page->magic = Magic;
        EndWrite(writing);
    }
}

namespace HmiCoordinateSetup
{
    namespace
    {
        HANDLE handle = NULL;
        Page* page = nullptr;

        void Open(const std::wstring& base)
        {
            if (page) return;
            void* location = nullptr;
            handle = RtCreateSharedMemory(PAGE_READWRITE, 0, sizeof(Page),
                (base + L".HMI_COORD_V1").c_str(), &location);
            if (!handle || !location)
            {
                if (handle) RtCloseHandle(handle);
                handle = NULL;
                DEBUG_PRINT("[HMI-COORD] Cannot create coordinate setup mapping.\n");
                return;
            }
            page = static_cast<Page*>(location);
            InterlockedExchange(reinterpret_cast<volatile LONG*>(&page->magic), 0);
            LARGE_INTEGER ticks{};
            RtQueryPerformanceCounter(&ticks);
            auto boot = static_cast<std::uint64_t>(ticks.QuadPart);
            if (!boot || boot == page->bootId) boot = page->bootId + 1ULL;
            std::memset(reinterpret_cast<unsigned char*>(page) + sizeof(page->magic), 0,
                sizeof(Page) - sizeof(page->magic));
            page->version = Version;
            page->bytes = sizeof(Page);
            page->bootId = boot ? boot : 1ULL;
            // The fast NC scan exposes Magic only after it publishes a live frame.
        }

        void Close()
        {
            if (page) InterlockedExchange(reinterpret_cast<volatile LONG*>(&page->magic), 0);
            page = nullptr;
            if (handle) { RtCloseHandle(handle); handle = NULL; }
        }
    }

    Page* Get() noexcept { return page; }
}

namespace HmiWcs
{
    namespace
    {
        HANDLE handle = NULL;
        HANDLE workpieceHandle = NULL;
        HANDLE electrodeOffsetHandle = NULL;
        Page* page = nullptr;
        ExtendedPage* extended = nullptr;
        WorkpiecePage* workpiece = nullptr;
        ElectrodeOffsetPage* electrodeOffsets = nullptr;

        void OpenWorkpiece(const std::wstring& base)
        {
            void* location = nullptr;
            workpieceHandle = RtCreateSharedMemory(PAGE_READWRITE, 0, sizeof(WorkpiecePage),
                (base + L".HMI_WORKPIECE_V1").c_str(), &location);
            SHARED_MEMORY_INFO info{};
            if (!workpieceHandle || !location || (reinterpret_cast<std::uintptr_t>(location) & 7U) ||
                !RtQuerySharedMemory(workpieceHandle, &info) || info.dwSize < sizeof(WorkpiecePage))
            {
                if (workpieceHandle) RtCloseHandle(workpieceHandle);
                workpieceHandle = NULL;
                DEBUG_PRINT("[HMI-WCS] Cannot create workpiece table companion mapping.\n");
                return;
            }
            workpiece = static_cast<WorkpiecePage*>(location);
            InterlockedExchange(reinterpret_cast<volatile LONG*>(&workpiece->magic), 0);
            std::memset(static_cast<unsigned char*>(location) + sizeof(workpiece->magic), 0,
                sizeof(WorkpiecePage) - sizeof(workpiece->magic));
            workpiece->version = Version;
            workpiece->bytes = static_cast<std::uint32_t>(sizeof(WorkpiecePage));
        }

        void OpenElectrodeOffsets(const std::wstring& base)
        {
            void* location = nullptr;
            electrodeOffsetHandle = RtCreateSharedMemory(PAGE_READWRITE, 0, sizeof(ElectrodeOffsetPage),
                (base + L".HMI_H_OFFSETS_V1").c_str(), &location);
            SHARED_MEMORY_INFO info{};
            if (!electrodeOffsetHandle || !location || (reinterpret_cast<std::uintptr_t>(location) & 7U) ||
                !RtQuerySharedMemory(electrodeOffsetHandle, &info) || info.dwSize < sizeof(ElectrodeOffsetPage))
            {
                if (electrodeOffsetHandle) RtCloseHandle(electrodeOffsetHandle);
                electrodeOffsetHandle = NULL;
                DEBUG_PRINT("[HMI-WCS] Cannot create electrode offset table companion mapping.\n");
                return;
            }
            electrodeOffsets = static_cast<ElectrodeOffsetPage*>(location);
            InterlockedExchange(reinterpret_cast<volatile LONG*>(&electrodeOffsets->magic), 0);
            std::memset(static_cast<unsigned char*>(location) + sizeof(electrodeOffsets->magic), 0,
                sizeof(ElectrodeOffsetPage) - sizeof(electrodeOffsets->magic));
            electrodeOffsets->version = Version;
            electrodeOffsets->bytes = static_cast<std::uint32_t>(sizeof(ElectrodeOffsetPage));
        }

        void Open(const std::wstring& base)
        {
            if (page) return;
            void* location = nullptr;
            const auto mappingName = base + L".HMI_WCS_V1";
            handle = RtCreateSharedMemory(PAGE_READWRITE, 0, sizeof(ExtendedPage),
                mappingName.c_str(), &location);
            const bool haveExtendedView = handle && location;
            if (!haveExtendedView)
            {
                // An older live HMI can still hold the prefix-sized mapping.
                if (handle) RtCloseHandle(handle);
                location = nullptr;
                handle = RtCreateSharedMemory(PAGE_READWRITE, 0, sizeof(Page),
                    mappingName.c_str(), &location);
            }
            SHARED_MEMORY_INFO info{};
            if (!handle || !location || (reinterpret_cast<std::uintptr_t>(location) & 7U) ||
                !RtQuerySharedMemory(handle, &info) || info.dwSize < sizeof(Page))
            {
                if (handle) RtCloseHandle(handle);
                handle = NULL;
                DEBUG_PRINT("[HMI-WCS] Cannot create coordinate table mapping.\n");
                return;
            }
            extended = haveExtendedView && info.dwSize >= sizeof(ExtendedPage) ?
                static_cast<ExtendedPage*>(location) : nullptr;
            page = extended ? &extended->prefix : static_cast<Page*>(location);
            InterlockedExchange(reinterpret_cast<volatile LONG*>(&page->magic), 0);
            LARGE_INTEGER ticks{};
            RtQueryPerformanceCounter(&ticks);
            auto boot = static_cast<std::uint64_t>(ticks.QuadPart);
            if (!boot || boot == page->boot) boot = page->boot + 1ULL;
            const auto mappingBytes = extended ? sizeof(ExtendedPage) : sizeof(Page);
            std::memset(static_cast<unsigned char*>(location) + sizeof(page->magic), 0,
                mappingBytes - sizeof(page->magic));
            page->version = Version;
            page->bytes = sizeof(Page);
            page->boot = boot ? boot : 1ULL;
            OpenWorkpiece(base);
            OpenElectrodeOffsets(base);
        }

        void Close()
        {
            if (page) InterlockedExchange(reinterpret_cast<volatile LONG*>(&page->magic), 0);
            if (workpiece) InterlockedExchange(reinterpret_cast<volatile LONG*>(&workpiece->magic), 0);
            if (electrodeOffsets) InterlockedExchange(reinterpret_cast<volatile LONG*>(&electrodeOffsets->magic), 0);
            page = nullptr;
            extended = nullptr;
            workpiece = nullptr;
            electrodeOffsets = nullptr;
            if (electrodeOffsetHandle) { RtCloseHandle(electrodeOffsetHandle); electrodeOffsetHandle = NULL; }
            if (workpieceHandle) { RtCloseHandle(workpieceHandle); workpieceHandle = NULL; }
            if (handle) { RtCloseHandle(handle); handle = NULL; }
        }
    }

    Page* Get() noexcept { return page; }
    ExtendedPage* GetExtended() noexcept { return extended; }
    WorkpiecePage* GetWorkpiece() noexcept { return workpiece; }
    ElectrodeOffsetPage* GetElectrodeOffsets() noexcept { return electrodeOffsets; }
}

namespace HmiMdi
{
    namespace
    {
        HANDLE handle = NULL;
        Page* page = nullptr;

        void Open(const std::wstring& base)
        {
            if (page) return;
            void* location = nullptr;
            handle = RtCreateSharedMemory(PAGE_READWRITE, 0, sizeof(Page),
                (base + L".HMI_MDI_V1").c_str(), &location);
            if (!handle || !location)
            {
                if (handle) RtCloseHandle(handle);
                handle = NULL;
                DEBUG_PRINT("[HMI-MDI] Cannot create MDI request mapping.\n");
                return;
            }

            page = static_cast<Page*>(location);
            InterlockedExchange(reinterpret_cast<volatile LONG*>(&page->magic), 0);
            LARGE_INTEGER ticks{};
            if (!RtQueryPerformanceCounter(&ticks) || ticks.QuadPart <= 0)
            {
                RtCloseHandle(handle);
                handle = NULL;
                page = nullptr;
                return;
            }
            auto boot = static_cast<std::uint64_t>(ticks.QuadPart);
            if (boot == page->boot) ++boot;
            std::memset(reinterpret_cast<unsigned char*>(page) + sizeof(page->magic), 0,
                sizeof(Page) - sizeof(page->magic));
            page->bytes = static_cast<std::uint32_t>(sizeof(Page));
            page->boot = boot;
        }

        void Close()
        {
            if (page) InterlockedExchange(reinterpret_cast<volatile LONG*>(&page->magic), 0);
            page = nullptr;
            if (handle) { RtCloseHandle(handle); handle = NULL; }
        }
    }

    Page* Get() noexcept { return page; }
}

namespace HmiNcLoad
{
    namespace
    {
        HANDLE handle = NULL;
        Page* page = nullptr;

        void Open(const std::wstring& base)
        {
            if (page) return;
            void* location = nullptr;
            handle = RtCreateSharedMemory(PAGE_READWRITE, 0, sizeof(Page),
                (base + L".HMI_NC_LOAD_V1").c_str(), &location);
            SHARED_MEMORY_INFO info{};
            LARGE_INTEGER ticks{};
            if (!handle || !location || (reinterpret_cast<std::uintptr_t>(location) & 7U) ||
                !RtQuerySharedMemory(handle, &info) || info.dwSize < sizeof(Page) ||
                !RtQueryPerformanceCounter(&ticks) || ticks.QuadPart <= 0)
            {
                if (handle) RtCloseHandle(handle);
                handle = NULL;
                DEBUG_PRINT("[HMI-NC-LOAD] Cannot create program load transaction mapping.\n");
                return;
            }

            page = static_cast<Page*>(location);
            InterlockedExchange(reinterpret_cast<volatile LONG*>(&page->magic), 0);
            auto boot = static_cast<std::uint64_t>(ticks.QuadPart);
            if (boot == page->boot) ++boot;
            std::memset(reinterpret_cast<unsigned char*>(page) + sizeof(page->magic), 0,
                sizeof(Page) - sizeof(page->magic));
            page->version = Version;
            page->bytes = static_cast<std::uint32_t>(sizeof(Page));
            page->boot = boot;
        }

        void Close()
        {
            if (page) InterlockedExchange(reinterpret_cast<volatile LONG*>(&page->magic), 0);
            page = nullptr;
            if (handle) { RtCloseHandle(handle); handle = NULL; }
        }
    }

    Page* Get() noexcept { return page; }
}

namespace HmiElectrode
{
    namespace
    {
        HANDLE handle = NULL;
        Page* page = nullptr;

        void Open(const std::wstring& base)
        {
            if (page) return;
            void* location = nullptr;
            handle = RtCreateSharedMemory(PAGE_READWRITE, 0, sizeof(Page),
                (base + L".HMI_ELECTRODE_V1").c_str(), &location);
            if (!handle || !location)
            {
                if (handle) RtCloseHandle(handle);
                handle = NULL;
                DEBUG_PRINT("[HMI-ELECTRODE] Cannot create telemetry mapping.\n");
                return;
            }
            page = static_cast<Page*>(location);
            InterlockedExchange(reinterpret_cast<volatile LONG*>(&page->magic), 0);
            std::memset(reinterpret_cast<unsigned char*>(page) + sizeof(page->magic), 0,
                sizeof(Page) - sizeof(page->magic));
            page->bytes = static_cast<std::uint32_t>(sizeof(Page));
        }

        void Close()
        {
            if (page) InterlockedExchange(reinterpret_cast<volatile LONG*>(&page->magic), 0);
            page = nullptr;
            if (handle) { RtCloseHandle(handle); handle = NULL; }
        }
    }

    Page* Get() noexcept { return page; }
}

namespace HmiMeasure
{
    namespace
    {
        HANDLE handle = NULL;
        Mapping* mapping = nullptr;

        void Open(const std::wstring& base)
        {
            if (mapping) return;
            void* location = nullptr;
            handle = RtCreateSharedMemory(PAGE_READWRITE, 0, sizeof(Mapping),
                (base + L".HMI_MEASURE_V1").c_str(), &location);
            SHARED_MEMORY_INFO info{};
            if (!handle || !location || (reinterpret_cast<std::uintptr_t>(location) & 7U) ||
                !RtQuerySharedMemory(handle, &info) || info.dwSize < sizeof(Mapping))
            {
                if (handle) RtCloseHandle(handle);
                handle = NULL;
                DEBUG_PRINT("[HMI-MEASURE] Cannot create telemetry mapping.\n");
                return;
            }
            mapping = static_cast<Mapping*>(location);
            Page* page = &mapping->status;
            InterlockedExchange(reinterpret_cast<volatile LONG*>(&page->magic), 0);
            std::memset(reinterpret_cast<unsigned char*>(mapping) + sizeof(page->magic), 0,
                sizeof(Mapping) - sizeof(page->magic));
            page->bytes = static_cast<std::uint32_t>(sizeof(Mapping));
        }

        void Close()
        {
            if (mapping) InterlockedExchange(reinterpret_cast<volatile LONG*>(&mapping->status.magic), 0);
            mapping = nullptr;
            if (handle) { RtCloseHandle(handle); handle = NULL; }
        }
    }

    Page* Get() noexcept { return mapping ? &mapping->status : nullptr; }
    Request* GetRequest() noexcept { return mapping ? &mapping->request : nullptr; }
}

namespace HmiHandJog
{
    namespace
    {
        HANDLE g_handle = NULL;
        Page* g_page = nullptr;
        bool g_priorityBlocked = false; // HMI bridge and NCPLC run on the same NC owner thread.

        void Open(const std::wstring& base)
        {
            if (g_page) return;
            void* location = nullptr;
            g_handle = RtCreateSharedMemory(PAGE_READWRITE, 0, sizeof(Page),
                (base + L".HAND_JOG_V1").c_str(), &location);
            if (!g_handle || !location)
            {
                if (g_handle) RtCloseHandle(g_handle);
                g_handle = NULL;
                DEBUG_PRINT("[HAND-JOG] Cannot create manual direction mapping.\n");
                return;
            }

            g_page = static_cast<Page*>(location);
            InterlockedExchange(reinterpret_cast<volatile LONG*>(&g_page->magic), 0);
            LARGE_INTEGER ticks{};
            if (!RtQueryPerformanceCounter(&ticks) || ticks.QuadPart <= 0)
            {
                RtCloseHandle(g_handle);
                g_handle = NULL;
                g_page = nullptr;
                return;
            }
            auto boot = static_cast<std::uint64_t>(ticks.QuadPart);
            if (boot == g_page->boot) ++boot;
            std::memset(reinterpret_cast<unsigned char*>(g_page) + sizeof(g_page->magic), 0,
                sizeof(Page) - sizeof(g_page->magic));
            g_page->bytes = static_cast<std::uint32_t>(sizeof(Page));
            g_page->boot = boot;
            g_priorityBlocked = false;
            // NCPLC publishes the signature once it publishes its live clock.
        }

        void Close()
        {
            if (g_page) InterlockedExchange(reinterpret_cast<volatile LONG*>(&g_page->magic), 0);
            g_page = nullptr;
            if (g_handle) { RtCloseHandle(g_handle); g_handle = NULL; }
            g_priorityBlocked = false;
        }
    }

    Page* Get() noexcept { return g_page; }
    void SetPriorityBlock(bool blocked) noexcept { g_priorityBlocked = blocked; }
    bool TakePriorityBlock() noexcept
    {
        const bool blocked = g_priorityBlocked;
        g_priorityBlocked = false;
        return blocked;
    }
}

namespace
{
    // EDM18: this producer mapping is intentionally independent of EDM_CNC_SHM.
    // NC's existing 100 ms owner-thread HMI task is its only publisher.
    constexpr const wchar_t* EDM_DIAG_SHM_NAME = L"OSCARMAX_EDM_DIAG";
    HANDLE g_hEdmDiagShm = NULL;
    SHM_EDM_DiagData* g_pEdmDiagData = nullptr;

    bool InitializeEDMDiagnosticSharedMemory()
    {
        if (g_pEdmDiagData != nullptr) return true;
        void* location = nullptr;
        g_hEdmDiagShm = RtCreateSharedMemory(PAGE_READWRITE, 0,
            sizeof(SHM_EDM_DiagData), EDM_DIAG_SHM_NAME, &location);
        if (g_hEdmDiagShm == NULL || location == nullptr)
        {
            if (g_hEdmDiagShm != NULL) RtCloseHandle(g_hEdmDiagShm);
            g_hEdmDiagShm = NULL;
            g_pEdmDiagData = nullptr;
            DEBUG_PRINT("[EDM18-SHM] WARNING create failed; GAP/recipe display unavailable.\n");
            return false;
        }
        g_pEdmDiagData = static_cast<SHM_EDM_DiagData*>(location);
        // A reader may retain the mapping through an RT restart. Mark it odd
        // before clearing either payload or header; never expose a torn old row.
        const std::uint32_t writing = (g_pEdmDiagData->Header.Sequence + 1U) | 1U;
        auto* sequence = reinterpret_cast<volatile LONG*>(
            &g_pEdmDiagData->Header.Sequence);
        InterlockedExchange(sequence, static_cast<LONG>(writing));
        MemoryBarrier();
        constexpr std::size_t beforeSequence = offsetof(SHM_EDM_DiagHeader, Sequence);
        auto* bytes = reinterpret_cast<unsigned char*>(g_pEdmDiagData);
        std::memset(bytes, 0, beforeSequence);
        std::memset(bytes + beforeSequence + sizeof(std::uint32_t), 0,
            sizeof(SHM_EDM_DiagData) - beforeSequence - sizeof(std::uint32_t));
        g_pEdmDiagData->Header.Magic = SHM_EDM_DIAG_MAGIC;
        g_pEdmDiagData->Header.VersionMajor = SHM_EDM_DIAG_VERSION_MAJOR;
        g_pEdmDiagData->Header.VersionMinor = SHM_EDM_DIAG_VERSION_MINOR;
        g_pEdmDiagData->Header.StructSize = SHM_EDM_DIAG_SIZE;
        g_pEdmDiagData->Recipe.FieldCapacity =
            static_cast<std::uint16_t>(SHM_EDM_DIAG_FIELD_CAPACITY);
        g_pEdmDiagData->Recipe.FieldRecordSize =
            static_cast<std::uint16_t>(SHM_EDM_DIAG_FIELD_SIZE);
        MemoryBarrier();
        InterlockedExchange(sequence, static_cast<LONG>(writing + 1U));
        DEBUG_PRINT("[EDM18-SHM] READY name=OSCARMAX_EDM_DIAG version=1.0 size=%u fields=%u readonly=1 legacyAbiUnchanged=1\n",
            SHM_EDM_DIAG_SIZE, SHM_EDM_DIAG_FIELD_CAPACITY);
        return true;
    }

    void ShutdownEDMDiagnosticSharedMemory()
    {
        g_pEdmDiagData = nullptr;
        if (g_hEdmDiagShm != NULL)
        {
            RtCloseHandle(g_hEdmDiagShm);
            g_hEdmDiagShm = NULL;
        }
    }

    // =====================================================================
    // Stage 12A.2 - OSCARMAX EtherCAT Online Diagnosis Shared Memory
    // =====================================================================

    constexpr const wchar_t*
        ECAT_DIAG_SHM_NAME =
        L"OSCARMAX_ECAT_DIAG";

    HANDLE
        g_hEtherCatDiagShm =
        NULL;

    SHM_ECAT_DiagData*
        g_pEtherCatDiagData =
        nullptr;


    // =====================================================================
    // Stage 12F.3B.2 - OSCARMAX EtherCAT Engineering Service SHM
    // =====================================================================

    constexpr const wchar_t*
        ECAT_SERVICE_SHM_NAME =
        L"OSCARMAX_ECAT_SERVICE";

    HANDLE
        g_hEtherCatServiceShm =
        NULL;

    SHM_ECAT_ServiceData*
        g_pEtherCatServiceData =
        nullptr;


    // =====================================================================
    // Stage 12E.4C - OSCARMAX EtherCAT SyncManager Live Diagnostic SHM
    // =====================================================================

    constexpr const wchar_t*
        ECAT_SM_DIAG_SHM_NAME =
        L"OSCARMAX_ECAT_SM_DIAG";

    HANDLE
        g_hEtherCatSmDiagShm =
        NULL;

    SHM_ECAT_SmDiagData*
        g_pEtherCatSmDiagData =
        nullptr;


    // =====================================================================
    // Stage 12E.5C - OSCARMAX EtherCAT FMMU Live Diagnostic SHM
    // =====================================================================

    constexpr const wchar_t*
        ECAT_FMMU_DIAG_SHM_NAME =
        L"OSCARMAX_ECAT_FMMU_DIAG";

    HANDLE
        g_hEtherCatFmmuDiagShm =
        NULL;

    SHM_ECAT_FmmuDiagData*
        g_pEtherCatFmmuDiagData =
        nullptr;


    // =====================================================================
    // Stage 12E.7C - OSCARMAX EtherCAT Watchdog Live Diagnostic SHM
    // =====================================================================
    //
    // Dedicated read-only Windows diagnostic channel for:
    //
    //     ESC 0x0400 Watchdog Divider
    //     ESC 0x0420 Process Data Watchdog Time
    //     ESC 0x0440 Process Data Watchdog Status
    //     ESC 0x0442 Process Data Watchdog Counter
    //
    // Producer:
    //     Priority-50 publisher
    //
    // Source:
    //     Priority-64 owner-safe RT diagnostic shadow
    //
    // Consumer:
    //     Windows ENI Tool read-only
    //
    // IMPORTANT:
    //
    // This Shared Memory mapping itself performs ZERO EtherCAT transactions.
    //
    // Source fingerprint:
    //
    //     OSCARMAX_ECAT_WATCHDOG_DIAG_SHM_12E7C_20260827
    //
    // =====================================================================

    constexpr const wchar_t*
        ECAT_WATCHDOG_DIAG_SHM_NAME =
        L"OSCARMAX_ECAT_WATCHDOG_DIAG";

    HANDLE
        g_hEtherCatWatchdogDiagShm =
        NULL;

    SHM_ECAT_WatchdogDiagData*
        g_pEtherCatWatchdogDiagData =
        nullptr;


    // =====================================================================
    // Stage 17A.3C.1 - OSCARMAX_ECAT_DC_QUAL_DIAG
    // =====================================================================

    constexpr const wchar_t*
        ECAT_DC_QUAL_DIAG_SHM_NAME =
        L"OSCARMAX_ECAT_DC_QUAL_DIAG";

    HANDLE
        g_hEtherCatDcQualDiagShm =
        NULL;

    SHM_ECAT_DcQualDiagData*
        g_pEtherCatDcQualDiagData =
        nullptr;


    // =====================================================================
    // Stage 17A.5.1 - OSCARMAX_ECAT_DC_V1A_DIAG
    // =====================================================================

    constexpr const wchar_t*
        ECAT_DC_V1A_DIAG_SHM_NAME =
        L"OSCARMAX_ECAT_DC_V1A_DIAG";

    HANDLE
        g_hEtherCatDcV1aDiagShm =
        NULL;

    SHM_ECAT_DcV1aDiagData*
        g_pEtherCatDcV1aDiagData =
        nullptr;


    // =====================================================================
    // Stage 17A.8.1 - OSCARMAX_ECAT_RX_CORR_DIAG
    // =====================================================================

    constexpr const wchar_t*
        ECAT_RX_CORR_DIAG_SHM_NAME =
        L"OSCARMAX_ECAT_RX_CORR_DIAG";

    HANDLE
        g_hEtherCatRxCorrDiagShm =
        NULL;

    SHM_ECAT_RxCorrDiagData*
        g_pEtherCatRxCorrDiagData =
        nullptr;


    // =====================================================================
    // DC-RX.4B - OSCARMAX_ECAT_RX_FORENSICS
    // =====================================================================

    constexpr const wchar_t*
        ECAT_RX_FORENSICS_SHM_NAME =
        L"OSCARMAX_ECAT_RX_FORENSICS";

    HANDLE
        g_hEtherCatRxForensicsShm =
        NULL;

    SHM_ECAT_RxForensicsData*
        g_pEtherCatRxForensicsData =
        nullptr;


    // =====================================================================
    // SyncManager Diagnostic Shared Memory
    // =====================================================================

    bool InitializeEtherCatSmDiagSharedMemory()
    {
        if (g_pEtherCatSmDiagData != nullptr)
        {
            return true;
        }

        DEBUG_PRINT(
            "[ECAT-SM-DIAG-SHM] Initializing Shared Memory: "
            "OSCARMAX_ECAT_SM_DIAG\n");

        DEBUG_PRINT(
            "[ECAT-SM-DIAG-SHM] Contract Size:%zu B | "
            "Header:%zu B | Entry:%zu B x %u | "
            "Slaves:%u | SM/Slave:%u\n",
            sizeof(SHM_ECAT_SmDiagData),
            sizeof(SHM_ECAT_SmDiagHeader),
            sizeof(SHM_ECAT_SmDiagEntry),
            static_cast<unsigned int>(
                SHM_ECAT_SM_DIAG_ENTRY_COUNT),
            static_cast<unsigned int>(
                SHM_ECAT_SM_DIAG_MAX_SLAVES),
            static_cast<unsigned int>(
                SHM_ECAT_SM_DIAG_MAX_SYNC_MANAGERS));

        void* pLocation = nullptr;

        g_hEtherCatSmDiagShm =
            RtCreateSharedMemory(
                PAGE_READWRITE,
                0,
                sizeof(SHM_ECAT_SmDiagData),
                ECAT_SM_DIAG_SHM_NAME,
                &pLocation);

        if (
            g_hEtherCatSmDiagShm == NULL ||
            pLocation == nullptr)
        {
            DEBUG_PRINT(
                "[ECAT-SM-DIAG-SHM] WARNING | "
                "Create failed. "
                "SyncManager Live Diagnosis unavailable; "
                "machine runtime will continue.\n");

            if (g_hEtherCatSmDiagShm != NULL)
            {
                RtCloseHandle(
                    g_hEtherCatSmDiagShm);

                g_hEtherCatSmDiagShm =
                    NULL;
            }

            g_pEtherCatSmDiagData =
                nullptr;

            return false;
        }

        g_pEtherCatSmDiagData =
            static_cast<
            SHM_ECAT_SmDiagData*>(
                pLocation);

        std::memset(
            g_pEtherCatSmDiagData,
            0,
            sizeof(SHM_ECAT_SmDiagData));

        SHM_ECAT_SmDiagHeader& header =
            g_pEtherCatSmDiagData->Header;

        header.Magic =
            SHM_ECAT_SM_DIAG_MAGIC;

        header.VersionMajor =
            SHM_ECAT_SM_DIAG_VERSION_MAJOR;

        header.VersionMinor =
            SHM_ECAT_SM_DIAG_VERSION_MINOR;

        header.StructSize =
            static_cast<uint32_t>(
                sizeof(SHM_ECAT_SmDiagData));

        header.Sequence =
            0u;

        header.Heartbeat =
            0u;

        header.PublishCount =
            0ULL;

        header.SlaveCount =
            0u;

        header.MaxSyncManagers =
            static_cast<uint16_t>(
                SHM_ECAT_SM_DIAG_MAX_SYNC_MANAGERS);

        for (
            uint32_t slave = 0u;
            slave <
            SHM_ECAT_SM_DIAG_MAX_SLAVES;
            ++slave)
        {
            for (
                uint32_t sm = 0u;
                sm <
                SHM_ECAT_SM_DIAG_MAX_SYNC_MANAGERS;
                ++sm)
            {
                const uint32_t flatIndex =
                    slave *
                    SHM_ECAT_SM_DIAG_MAX_SYNC_MANAGERS +
                    sm;

                SHM_ECAT_SmDiagEntry& entry =
                    g_pEtherCatSmDiagData
                    ->Entries[flatIndex];

                entry.SlavePosition =
                    static_cast<uint16_t>(
                        slave);

                entry.SmIndex =
                    static_cast<uint8_t>(
                        sm);

                entry.RegisterAddress =
                    static_cast<uint16_t>(
                        0x0800u +
                        static_cast<uint16_t>(
                            sm * 8u));
            }
        }

        DEBUG_PRINT(
            "[ECAT-SM-DIAG-SHM] READY | "
            "Name:OSCARMAX_ECAT_SM_DIAG | "
            "Magic:0x%08X | Version:%u.%u | "
            "Size:%u B | Slots:%u | "
            "ReadOnlyContract:YES | "
            "Publisher:NOT_YET_ACTIVE\n",
            static_cast<unsigned int>(
                header.Magic),
            static_cast<unsigned int>(
                header.VersionMajor),
            static_cast<unsigned int>(
                header.VersionMinor),
            static_cast<unsigned int>(
                header.StructSize),
            static_cast<unsigned int>(
                SHM_ECAT_SM_DIAG_ENTRY_COUNT));

        return true;
    }


    void ShutdownEtherCatSmDiagSharedMemory()
    {
        if (g_hEtherCatSmDiagShm != NULL)
        {
            RtCloseHandle(
                g_hEtherCatSmDiagShm);

            g_hEtherCatSmDiagShm =
                NULL;

            g_pEtherCatSmDiagData =
                nullptr;

            DEBUG_PRINT(
                "[ECAT-SM-DIAG-SHM] "
                "Shared Memory Closed.\n");
        }
    }


    // =====================================================================
    // FMMU Diagnostic Shared Memory
    // =====================================================================

    bool InitializeEtherCatFmmuDiagSharedMemory()
    {
        if (g_pEtherCatFmmuDiagData != nullptr)
        {
            return true;
        }

        DEBUG_PRINT(
            "[ECAT-FMMU-DIAG-SHM] Initializing Shared Memory: "
            "OSCARMAX_ECAT_FMMU_DIAG\n");

        DEBUG_PRINT(
            "[ECAT-FMMU-DIAG-SHM] Contract Size:%zu B | "
            "Header:%zu B | Entry:%zu B x %u | "
            "Slaves:%u | FMMU/Slave:%u\n",
            sizeof(SHM_ECAT_FmmuDiagData),
            sizeof(SHM_ECAT_FmmuDiagHeader),
            sizeof(SHM_ECAT_FmmuDiagEntry),
            static_cast<unsigned int>(
                SHM_ECAT_FMMU_DIAG_ENTRY_COUNT),
            static_cast<unsigned int>(
                SHM_ECAT_FMMU_DIAG_MAX_SLAVES),
            static_cast<unsigned int>(
                SHM_ECAT_FMMU_DIAG_MAX_FMMUS));

        void* pLocation = nullptr;

        g_hEtherCatFmmuDiagShm =
            RtCreateSharedMemory(
                PAGE_READWRITE,
                0,
                sizeof(SHM_ECAT_FmmuDiagData),
                ECAT_FMMU_DIAG_SHM_NAME,
                &pLocation);

        if (
            g_hEtherCatFmmuDiagShm == NULL ||
            pLocation == nullptr)
        {
            DEBUG_PRINT(
                "[ECAT-FMMU-DIAG-SHM] WARNING | "
                "Create failed. "
                "FMMU Live Diagnosis unavailable; "
                "machine runtime will continue.\n");

            if (g_hEtherCatFmmuDiagShm != NULL)
            {
                RtCloseHandle(
                    g_hEtherCatFmmuDiagShm);

                g_hEtherCatFmmuDiagShm =
                    NULL;
            }

            g_pEtherCatFmmuDiagData =
                nullptr;

            return false;
        }

        g_pEtherCatFmmuDiagData =
            static_cast<
            SHM_ECAT_FmmuDiagData*>(
                pLocation);

        std::memset(
            g_pEtherCatFmmuDiagData,
            0,
            sizeof(SHM_ECAT_FmmuDiagData));

        SHM_ECAT_FmmuDiagHeader& header =
            g_pEtherCatFmmuDiagData->Header;

        header.Magic =
            SHM_ECAT_FMMU_DIAG_MAGIC;

        header.VersionMajor =
            SHM_ECAT_FMMU_DIAG_VERSION_MAJOR;

        header.VersionMinor =
            SHM_ECAT_FMMU_DIAG_VERSION_MINOR;

        header.StructSize =
            static_cast<uint32_t>(
                sizeof(SHM_ECAT_FmmuDiagData));

        header.Sequence =
            0u;

        header.Heartbeat =
            0u;

        header.PublishCount =
            0ULL;

        header.SlaveCount =
            0u;

        header.MaxFmmus =
            static_cast<uint16_t>(
                SHM_ECAT_FMMU_DIAG_MAX_FMMUS);

        for (
            uint32_t slave = 0u;
            slave <
            SHM_ECAT_FMMU_DIAG_MAX_SLAVES;
            ++slave)
        {
            for (
                uint32_t fmmu = 0u;
                fmmu <
                SHM_ECAT_FMMU_DIAG_MAX_FMMUS;
                ++fmmu)
            {
                const uint32_t flatIndex =
                    slave *
                    SHM_ECAT_FMMU_DIAG_MAX_FMMUS +
                    fmmu;

                SHM_ECAT_FmmuDiagEntry& entry =
                    g_pEtherCatFmmuDiagData
                    ->Entries[flatIndex];

                entry.SlavePosition =
                    static_cast<uint16_t>(
                        slave);

                entry.FmmuIndex =
                    static_cast<uint8_t>(
                        fmmu);

                entry.RegisterAddress =
                    static_cast<uint16_t>(
                        0x0600u +
                        static_cast<uint16_t>(
                            fmmu * 16u));
            }
        }

        DEBUG_PRINT(
            "[ECAT-FMMU-DIAG-SHM] READY | "
            "Name:OSCARMAX_ECAT_FMMU_DIAG | "
            "Magic:0x%08X | Version:%u.%u | "
            "Size:%u B | Slots:%u | "
            "ReadOnlyContract:YES | "
            "Publisher:NOT_YET_ACTIVE\n",
            static_cast<unsigned int>(
                header.Magic),
            static_cast<unsigned int>(
                header.VersionMajor),
            static_cast<unsigned int>(
                header.VersionMinor),
            static_cast<unsigned int>(
                header.StructSize),
            static_cast<unsigned int>(
                SHM_ECAT_FMMU_DIAG_ENTRY_COUNT));

        return true;
    }


    void ShutdownEtherCatFmmuDiagSharedMemory()
    {
        if (g_hEtherCatFmmuDiagShm != NULL)
        {
            RtCloseHandle(
                g_hEtherCatFmmuDiagShm);

            g_hEtherCatFmmuDiagShm =
                NULL;

            g_pEtherCatFmmuDiagData =
                nullptr;

            DEBUG_PRINT(
                "[ECAT-FMMU-DIAG-SHM] "
                "Shared Memory Closed.\n");
        }
    }


    // =====================================================================
    // Stage 12E.7C - Watchdog Diagnostic Shared Memory
    // =====================================================================

    bool InitializeEtherCatWatchdogDiagSharedMemory()
    {
        if (g_pEtherCatWatchdogDiagData != nullptr)
        {
            return true;
        }

        DEBUG_PRINT(
            "[ECAT-WATCHDOG-DIAG-SHM] "
            "Initializing Shared Memory: "
            "OSCARMAX_ECAT_WATCHDOG_DIAG\n");

        DEBUG_PRINT(
            "[ECAT-WATCHDOG-DIAG-SHM] "
            "Contract Size:%zu B | Header:%zu B | "
            "Entry:%zu B x %u | Slaves:%u\n",
            sizeof(SHM_ECAT_WatchdogDiagData),
            sizeof(SHM_ECAT_WatchdogDiagHeader),
            sizeof(SHM_ECAT_WatchdogDiagEntry),
            static_cast<unsigned int>(
                SHM_ECAT_WATCHDOG_DIAG_MAX_SLAVES),
            static_cast<unsigned int>(
                SHM_ECAT_WATCHDOG_DIAG_MAX_SLAVES));

        void* pLocation =
            nullptr;

        g_hEtherCatWatchdogDiagShm =
            RtCreateSharedMemory(
                PAGE_READWRITE,
                0,
                sizeof(
                    SHM_ECAT_WatchdogDiagData),
                ECAT_WATCHDOG_DIAG_SHM_NAME,
                &pLocation);

        if (
            g_hEtherCatWatchdogDiagShm == NULL ||
            pLocation == nullptr)
        {
            DEBUG_PRINT(
                "[ECAT-WATCHDOG-DIAG-SHM] WARNING | "
                "Create failed. "
                "Watchdog Live Diagnosis unavailable; "
                "machine runtime will continue.\n");

            if (
                g_hEtherCatWatchdogDiagShm !=
                NULL)
            {
                RtCloseHandle(
                    g_hEtherCatWatchdogDiagShm);

                g_hEtherCatWatchdogDiagShm =
                    NULL;
            }

            g_pEtherCatWatchdogDiagData =
                nullptr;

            return false;
        }

        g_pEtherCatWatchdogDiagData =
            static_cast<
            SHM_ECAT_WatchdogDiagData*>(
                pLocation);

        std::memset(
            g_pEtherCatWatchdogDiagData,
            0,
            sizeof(
                SHM_ECAT_WatchdogDiagData));

        SHM_ECAT_WatchdogDiagHeader& header =
            g_pEtherCatWatchdogDiagData->Header;

        header.Magic =
            SHM_ECAT_WATCHDOG_DIAG_MAGIC;

        header.VersionMajor =
            SHM_ECAT_WATCHDOG_DIAG_VERSION_MAJOR;

        header.VersionMinor =
            SHM_ECAT_WATCHDOG_DIAG_VERSION_MINOR;

        header.StructSize =
            static_cast<uint32_t>(
                sizeof(
                    SHM_ECAT_WatchdogDiagData));

        header.Sequence =
            0u;

        header.Heartbeat =
            0u;

        header.PublishCount =
            0ULL;

        header.SlaveCount =
            0u;

        header.MaxSlaves =
            static_cast<uint16_t>(
                SHM_ECAT_WATCHDOG_DIAG_MAX_SLAVES);

        for (
            uint32_t slave = 0u;
            slave <
            SHM_ECAT_WATCHDOG_DIAG_MAX_SLAVES;
            ++slave)
        {
            SHM_ECAT_WatchdogDiagEntry& entry =
                g_pEtherCatWatchdogDiagData
                ->Entries[slave];

            entry.SlavePosition =
                static_cast<uint16_t>(
                    slave);

            entry.Valid =
                0u;
        }

        DEBUG_PRINT(
            "[ECAT-WATCHDOG-DIAG-SHM] READY | "
            "Name:OSCARMAX_ECAT_WATCHDOG_DIAG | "
            "Magic:0x%08X | Version:%u.%u | "
            "Size:%u B | Slots:%u | "
            "ReadOnlyContract:YES | "
            "Publisher:NOT_YET_ACTIVE | "
            "EtherCATTrafficAdded:NO\n",
            static_cast<unsigned int>(
                header.Magic),
            static_cast<unsigned int>(
                header.VersionMajor),
            static_cast<unsigned int>(
                header.VersionMinor),
            static_cast<unsigned int>(
                header.StructSize),
            static_cast<unsigned int>(
                SHM_ECAT_WATCHDOG_DIAG_MAX_SLAVES));

        return true;
    }


    void ShutdownEtherCatWatchdogDiagSharedMemory()
    {
        if (
            g_hEtherCatWatchdogDiagShm !=
            NULL)
        {
            RtCloseHandle(
                g_hEtherCatWatchdogDiagShm);

            g_hEtherCatWatchdogDiagShm =
                NULL;

            g_pEtherCatWatchdogDiagData =
                nullptr;

            DEBUG_PRINT(
                "[ECAT-WATCHDOG-DIAG-SHM] "
                "Shared Memory Closed.\n");
        }
    }


    // =====================================================================
    // Main EtherCAT Online Diagnostic Shared Memory
    // =====================================================================

    bool InitializeEtherCatDiagSharedMemory()
    {
        if (g_pEtherCatDiagData != nullptr)
        {
            return true;
        }

        DEBUG_PRINT(
            "[ECAT-DIAG-SHM] Initializing Shared Memory: "
            "OSCARMAX_ECAT_DIAG\n");

        DEBUG_PRINT(
            "[ECAT-DIAG-SHM] Contract Size:%zu B | "
            "Master:%zu B | Slave:%zu B x %u | "
            "ProcessImage:%u B\n",
            sizeof(SHM_ECAT_DiagData),
            sizeof(SHM_ECAT_DiagMasterStatus),
            sizeof(SHM_ECAT_DiagSlaveStatus),
            static_cast<unsigned int>(
                SHM_ECAT_DIAG_MAX_SLAVES),
            static_cast<unsigned int>(
                SHM_ECAT_DIAG_PROCESS_IMAGE_CAPACITY));

        void* pLocation =
            nullptr;

        g_hEtherCatDiagShm =
            RtCreateSharedMemory(
                PAGE_READWRITE,
                0,
                sizeof(SHM_ECAT_DiagData),
                ECAT_DIAG_SHM_NAME,
                &pLocation);

        if (
            g_hEtherCatDiagShm == NULL ||
            pLocation == nullptr)
        {
            DEBUG_PRINT(
                "[ECAT-DIAG-SHM] WARNING | "
                "Create failed. "
                "EtherCAT Online Diagnosis unavailable; "
                "machine runtime will continue.\n");

            if (g_hEtherCatDiagShm != NULL)
            {
                RtCloseHandle(
                    g_hEtherCatDiagShm);

                g_hEtherCatDiagShm =
                    NULL;
            }

            g_pEtherCatDiagData =
                nullptr;

            return false;
        }

        g_pEtherCatDiagData =
            static_cast<
            SHM_ECAT_DiagData*>(
                pLocation);

        std::memset(
            g_pEtherCatDiagData,
            0,
            sizeof(SHM_ECAT_DiagData));

        SHM_ECAT_DiagMasterStatus& master =
            g_pEtherCatDiagData->Master;

        master.Magic =
            SHM_ECAT_DIAG_MAGIC;

        master.VersionMajor =
            SHM_ECAT_DIAG_VERSION_MAJOR;

        master.VersionMinor =
            SHM_ECAT_DIAG_VERSION_MINOR;

        master.StructSize =
            static_cast<uint32_t>(
                sizeof(SHM_ECAT_DiagData));

        master.ProcessImageCapacity =
            SHM_ECAT_DIAG_PROCESS_IMAGE_CAPACITY;

        master.DcReferenceSlave =
            0xFFFFu;

        master.DcReferenceConfigAddr =
            0u;

        master.Sequence =
            0u;

        for (
            uint32_t i = 0;
            i <
            SHM_ECAT_DIAG_MAX_SLAVES;
            ++i)
        {
            g_pEtherCatDiagData
                ->Slaves[i]
                .Position =
                static_cast<uint16_t>(
                    i);

            g_pEtherCatDiagData
                ->Slaves[i]
                .OutputOffset =
                -1;

            g_pEtherCatDiagData
                ->Slaves[i]
                .InputOffset =
                -1;
        }

        DEBUG_PRINT(
            "[ECAT-DIAG-SHM] READY | "
            "Name:OSCARMAX_ECAT_DIAG | "
            "Magic:0x%08X | Version:%u.%u | "
            "Size:%u B | "
            "ReadOnlyContract:YES | "
            "Publisher:NOT_YET_ACTIVE\n",
            static_cast<unsigned int>(
                master.Magic),
            static_cast<unsigned int>(
                master.VersionMajor),
            static_cast<unsigned int>(
                master.VersionMinor),
            static_cast<unsigned int>(
                master.StructSize));

        return true;
    }


    void ShutdownEtherCatDiagSharedMemory()
    {
        if (g_hEtherCatDiagShm != NULL)
        {
            RtCloseHandle(
                g_hEtherCatDiagShm);

            g_hEtherCatDiagShm =
                NULL;

            g_pEtherCatDiagData =
                nullptr;

            DEBUG_PRINT(
                "[ECAT-DIAG-SHM] "
                "Shared Memory Closed.\n");
        }
    }


    // =====================================================================
    // EtherCAT Engineering Service Shared Memory
    // =====================================================================

    bool InitializeEtherCatServiceSharedMemory()
    {
        if (g_pEtherCatServiceData != nullptr)
        {
            return true;
        }

        DEBUG_PRINT(
            "[ECAT-SERVICE-SHM] "
            "Initializing Shared Memory: "
            "OSCARMAX_ECAT_SERVICE\n");

        DEBUG_PRINT(
            "[ECAT-SERVICE-SHM] "
            "Contract Size:%zu B | "
            "Version:%u.%u | "
            "Operation:SDO_READ\n",
            sizeof(SHM_ECAT_ServiceData),
            static_cast<unsigned int>(
                SHM_ECAT_SERVICE_VERSION_MAJOR),
            static_cast<unsigned int>(
                SHM_ECAT_SERVICE_VERSION_MINOR));

        void* pLocation =
            nullptr;

        g_hEtherCatServiceShm =
            RtCreateSharedMemory(
                PAGE_READWRITE,
                0,
                sizeof(
                    SHM_ECAT_ServiceData),
                ECAT_SERVICE_SHM_NAME,
                &pLocation);

        if (
            g_hEtherCatServiceShm == NULL ||
            pLocation == nullptr)
        {
            DEBUG_PRINT(
                "[ECAT-SERVICE-SHM] WARNING | "
                "Create failed. "
                "ENI Tool SDO service unavailable; "
                "machine runtime will continue.\n");

            if (
                g_hEtherCatServiceShm !=
                NULL)
            {
                RtCloseHandle(
                    g_hEtherCatServiceShm);

                g_hEtherCatServiceShm =
                    NULL;
            }

            g_pEtherCatServiceData =
                nullptr;

            return false;
        }

        g_pEtherCatServiceData =
            static_cast<
            SHM_ECAT_ServiceData*>(
                pLocation);

        std::memset(
            g_pEtherCatServiceData,
            0,
            sizeof(
                SHM_ECAT_ServiceData));

        g_pEtherCatServiceData->Magic =
            SHM_ECAT_SERVICE_MAGIC;

        g_pEtherCatServiceData
            ->VersionMajor =
            SHM_ECAT_SERVICE_VERSION_MAJOR;

        g_pEtherCatServiceData
            ->VersionMinor =
            SHM_ECAT_SERVICE_VERSION_MINOR;

        g_pEtherCatServiceData
            ->StructSize =
            static_cast<uint32_t>(
                sizeof(
                    SHM_ECAT_ServiceData));

        g_pEtherCatServiceData
            ->ServerState =
            SHM_ECAT_SERVICE_SERVER_OFFLINE;

        g_pEtherCatServiceData
            ->ResultCode =
            SHM_ECAT_SERVICE_RESULT_NONE;

        DEBUG_PRINT(
            "[ECAT-SERVICE-SHM] READY | "
            "Name:OSCARMAX_ECAT_SERVICE | "
            "Magic:0x%08X | Version:%u.%u | "
            "Size:%u B | "
            "Server:OFFLINE_WAIT_BRIDGE | "
            "SDOReadTransport:CONTRACT_ONLY\n",
            static_cast<unsigned int>(
                g_pEtherCatServiceData->Magic),
            static_cast<unsigned int>(
                g_pEtherCatServiceData
                ->VersionMajor),
            static_cast<unsigned int>(
                g_pEtherCatServiceData
                ->VersionMinor),
            static_cast<unsigned int>(
                g_pEtherCatServiceData
                ->StructSize));

        return true;
    }


    void ShutdownEtherCatServiceSharedMemory()
    {
        if (
            g_hEtherCatServiceShm !=
            NULL)
        {
            if (
                g_pEtherCatServiceData !=
                nullptr)
            {
                g_pEtherCatServiceData
                    ->ServerState =
                    SHM_ECAT_SERVICE_SERVER_OFFLINE;
            }

            RtCloseHandle(
                g_hEtherCatServiceShm);

            g_hEtherCatServiceShm =
                NULL;

            g_pEtherCatServiceData =
                nullptr;

            DEBUG_PRINT(
                "[ECAT-SERVICE-SHM] "
                "Shared Memory Closed.\n");
        }
    }
}


// =====================================================================
// Stage 17A.3C.1 - DC Qualification Diagnostic Shared Memory
// =====================================================================

namespace
{
    bool InitializeEtherCatDcQualificationDiagSharedMemory()
    {
        if (g_pEtherCatDcQualDiagData != nullptr)
        {
            return true;
        }


        DEBUG_PRINT(
            "[ECAT-DC-QUAL-SHM] Initializing "
            "OSCARMAX_ECAT_DC_QUAL_DIAG\n");


        void* pLocation =
            nullptr;


        g_hEtherCatDcQualDiagShm =
            RtCreateSharedMemory(
                PAGE_READWRITE,
                0,
                sizeof(SHM_ECAT_DcQualDiagData),
                ECAT_DC_QUAL_DIAG_SHM_NAME,
                &pLocation);


        if (g_hEtherCatDcQualDiagShm == NULL ||
            pLocation == nullptr)
        {
            DEBUG_PRINT(
                "[ECAT-DC-QUAL-SHM] WARNING | "
                "Create failed.\n");


            if (g_hEtherCatDcQualDiagShm != NULL)
            {
                RtCloseHandle(
                    g_hEtherCatDcQualDiagShm);

                g_hEtherCatDcQualDiagShm =
                    NULL;
            }


            g_pEtherCatDcQualDiagData =
                nullptr;

            return false;
        }


        g_pEtherCatDcQualDiagData =
            static_cast<SHM_ECAT_DcQualDiagData*>(
                pLocation);


        std::memset(
            g_pEtherCatDcQualDiagData,
            0,
            sizeof(SHM_ECAT_DcQualDiagData));


        g_pEtherCatDcQualDiagData->Header.Magic =
            SHM_ECAT_DC_QUAL_DIAG_MAGIC;

        g_pEtherCatDcQualDiagData->Header.VersionMajor =
            SHM_ECAT_DC_QUAL_DIAG_VERSION_MAJOR;

        g_pEtherCatDcQualDiagData->Header.VersionMinor =
            SHM_ECAT_DC_QUAL_DIAG_VERSION_MINOR;

        g_pEtherCatDcQualDiagData->Header.StructSize =
            static_cast<uint32_t>(
                sizeof(SHM_ECAT_DcQualDiagData));

        g_pEtherCatDcQualDiagData->Header.Capacity =
            SHM_ECAT_DC_QUAL_DIAG_CAPACITY;

        g_pEtherCatDcQualDiagData->Header.Reserved32[0] =
            static_cast<uint32_t>(
                SHM_ECAT_DC_QUAL_DIAG_NEAR_MAD_PPB);

        g_pEtherCatDcQualDiagData->Header.Reserved32[1] =
            static_cast<uint32_t>(
                SHM_ECAT_DC_QUAL_DIAG_BAD_MAD_PPB);


        DEBUG_PRINT(
            "[ECAT-DC-QUAL-SHM] ACTIVE | "
            "Size:%zu B | Capacity:%u | "
            "Near:%d ppb | Bad:%d ppb\n",
            sizeof(SHM_ECAT_DcQualDiagData),
            static_cast<unsigned int>(
                SHM_ECAT_DC_QUAL_DIAG_CAPACITY),
            SHM_ECAT_DC_QUAL_DIAG_NEAR_MAD_PPB,
            SHM_ECAT_DC_QUAL_DIAG_BAD_MAD_PPB);


        return true;
    }


    void ShutdownEtherCatDcQualificationDiagSharedMemory()
    {
        g_pEtherCatDcQualDiagData =
            nullptr;


        if (g_hEtherCatDcQualDiagShm != NULL)
        {
            RtCloseHandle(
                g_hEtherCatDcQualDiagShm);

            g_hEtherCatDcQualDiagShm =
                NULL;


            DEBUG_PRINT(
                "[ECAT-DC-QUAL-SHM] Closed.\n");
        }
    }
}


// =====================================================================
// Stage 17A.5.1 - DC V1A Observer Diagnostic Shared Memory
// =====================================================================

namespace
{
    bool InitializeEtherCatDcV1aDiagSharedMemory()
    {
        if (g_pEtherCatDcV1aDiagData != nullptr)
        {
            return true;
        }

        DEBUG_PRINT(
            "[ECAT-DC-V1A-SHM] Initializing "
            "OSCARMAX_ECAT_DC_V1A_DIAG\n");

        void* pLocation =
            nullptr;

        g_hEtherCatDcV1aDiagShm =
            RtCreateSharedMemory(
                PAGE_READWRITE,
                0,
                sizeof(SHM_ECAT_DcV1aDiagData),
                ECAT_DC_V1A_DIAG_SHM_NAME,
                &pLocation);

        if (g_hEtherCatDcV1aDiagShm == NULL ||
            pLocation == nullptr)
        {
            DEBUG_PRINT(
                "[ECAT-DC-V1A-SHM] WARNING | Create failed.\n");

            if (g_hEtherCatDcV1aDiagShm != NULL)
            {
                RtCloseHandle(
                    g_hEtherCatDcV1aDiagShm);

                g_hEtherCatDcV1aDiagShm =
                    NULL;
            }

            g_pEtherCatDcV1aDiagData =
                nullptr;

            return false;
        }

        g_pEtherCatDcV1aDiagData =
            static_cast<SHM_ECAT_DcV1aDiagData*>(
                pLocation);

        std::memset(
            g_pEtherCatDcV1aDiagData,
            0,
            sizeof(SHM_ECAT_DcV1aDiagData));

        g_pEtherCatDcV1aDiagData->Header.Magic =
            SHM_ECAT_DC_V1A_DIAG_MAGIC;

        g_pEtherCatDcV1aDiagData->Header.VersionMajor =
            SHM_ECAT_DC_V1A_DIAG_VERSION_MAJOR;

        g_pEtherCatDcV1aDiagData->Header.VersionMinor =
            SHM_ECAT_DC_V1A_DIAG_VERSION_MINOR;

        g_pEtherCatDcV1aDiagData->Header.StructSize =
            static_cast<uint32_t>(
                sizeof(SHM_ECAT_DcV1aDiagData));

        g_pEtherCatDcV1aDiagData->Header.Capacity =
            SHM_ECAT_DC_V1A_DIAG_CAPACITY;

        DEBUG_PRINT(
            "[ECAT-DC-V1A-SHM] ACTIVE | "
            "Size:%zu B | Capacity:%u\n",
            sizeof(SHM_ECAT_DcV1aDiagData),
            static_cast<unsigned int>(
                SHM_ECAT_DC_V1A_DIAG_CAPACITY));

        return true;
    }


    void ShutdownEtherCatDcV1aDiagSharedMemory()
    {
        g_pEtherCatDcV1aDiagData =
            nullptr;

        if (g_hEtherCatDcV1aDiagShm != NULL)
        {
            RtCloseHandle(
                g_hEtherCatDcV1aDiagShm);

            g_hEtherCatDcV1aDiagShm =
                NULL;

            DEBUG_PRINT(
                "[ECAT-DC-V1A-SHM] Closed.\n");
        }
    }
}


// =====================================================================
// Stage 17A.8.1 - RX / V1A Correlation Diagnostic Shared Memory
// =====================================================================

namespace
{
    bool InitializeEtherCatRxCorrelationDiagSharedMemory()
    {
        if (g_pEtherCatRxCorrDiagData != nullptr)
        {
            return true;
        }


        DEBUG_PRINT(
            "[ECAT-RX-CORR-SHM] Initializing "
            "OSCARMAX_ECAT_RX_CORR_DIAG\n");


        void* pLocation =
            nullptr;


        g_hEtherCatRxCorrDiagShm =
            RtCreateSharedMemory(
                PAGE_READWRITE,
                0,
                sizeof(SHM_ECAT_RxCorrDiagData),
                ECAT_RX_CORR_DIAG_SHM_NAME,
                &pLocation);


        if (g_hEtherCatRxCorrDiagShm == NULL ||
            pLocation == nullptr)
        {
            DEBUG_PRINT(
                "[ECAT-RX-CORR-SHM] WARNING | Create failed.\n");


            if (g_hEtherCatRxCorrDiagShm != NULL)
            {
                RtCloseHandle(
                    g_hEtherCatRxCorrDiagShm);

                g_hEtherCatRxCorrDiagShm =
                    NULL;
            }


            g_pEtherCatRxCorrDiagData =
                nullptr;

            return false;
        }


        g_pEtherCatRxCorrDiagData =
            static_cast<SHM_ECAT_RxCorrDiagData*>(
                pLocation);


        std::memset(
            g_pEtherCatRxCorrDiagData,
            0,
            sizeof(SHM_ECAT_RxCorrDiagData));


        g_pEtherCatRxCorrDiagData->Header.Magic =
            SHM_ECAT_RX_CORR_DIAG_MAGIC;

        g_pEtherCatRxCorrDiagData->Header.VersionMajor =
            SHM_ECAT_RX_CORR_DIAG_VERSION_MAJOR;

        g_pEtherCatRxCorrDiagData->Header.VersionMinor =
            SHM_ECAT_RX_CORR_DIAG_VERSION_MINOR;

        g_pEtherCatRxCorrDiagData->Header.StructSize =
            static_cast<uint32_t>(
                sizeof(SHM_ECAT_RxCorrDiagData));

        g_pEtherCatRxCorrDiagData->Header.Capacity =
            SHM_ECAT_RX_CORR_DIAG_CAPACITY;


        DEBUG_PRINT(
            "[ECAT-RX-CORR-SHM] ACTIVE | "
            "Size:%zu B | Capacity:%u | Cadence:~1s\n",
            sizeof(SHM_ECAT_RxCorrDiagData),
            static_cast<unsigned int>(
                SHM_ECAT_RX_CORR_DIAG_CAPACITY));


        return true;
    }


    void ShutdownEtherCatRxCorrelationDiagSharedMemory()
    {
        g_pEtherCatRxCorrDiagData =
            nullptr;


        if (g_hEtherCatRxCorrDiagShm != NULL)
        {
            RtCloseHandle(
                g_hEtherCatRxCorrDiagShm);

            g_hEtherCatRxCorrDiagShm =
                NULL;


            DEBUG_PRINT(
                "[ECAT-RX-CORR-SHM] Closed.\n");
        }
    }
}


// =====================================================================
// DC-RX.4B - RX Incident Forensics Shared Memory
// =====================================================================

namespace
{
    bool InitializeEtherCatRxForensicsSharedMemory()
    {
        if (g_pEtherCatRxForensicsData != nullptr)
        {
            return true;
        }

        DEBUG_PRINT(
            "[ECAT-RX-FORENSICS-SHM] Initializing "
            "OSCARMAX_ECAT_RX_FORENSICS\n");

        void* pLocation =
            nullptr;

        g_hEtherCatRxForensicsShm =
            RtCreateSharedMemory(
                PAGE_READWRITE,
                0,
                sizeof(SHM_ECAT_RxForensicsData),
                ECAT_RX_FORENSICS_SHM_NAME,
                &pLocation);

        if (g_hEtherCatRxForensicsShm == NULL ||
            pLocation == nullptr)
        {
            DEBUG_PRINT(
                "[ECAT-RX-FORENSICS-SHM] WARNING | "
                "Create failed. RX forensics UI/package unavailable; "
                "machine runtime will continue.\n");

            if (g_hEtherCatRxForensicsShm != NULL)
            {
                RtCloseHandle(
                    g_hEtherCatRxForensicsShm);

                g_hEtherCatRxForensicsShm =
                    NULL;
            }

            g_pEtherCatRxForensicsData =
                nullptr;

            return false;
        }

        g_pEtherCatRxForensicsData =
            static_cast<SHM_ECAT_RxForensicsData*>(
                pLocation);

        std::memset(
            g_pEtherCatRxForensicsData,
            0,
            sizeof(SHM_ECAT_RxForensicsData));

        g_pEtherCatRxForensicsData->Header.Magic =
            SHM_ECAT_RX_FORENSICS_MAGIC;

        g_pEtherCatRxForensicsData->Header.VersionMajor =
            SHM_ECAT_RX_FORENSICS_VERSION_MAJOR;

        g_pEtherCatRxForensicsData->Header.VersionMinor =
            SHM_ECAT_RX_FORENSICS_VERSION_MINOR;

        g_pEtherCatRxForensicsData->Header.StructSize =
            static_cast<uint32_t>(
                sizeof(SHM_ECAT_RxForensicsData));

        g_pEtherCatRxForensicsData->Header.IncidentCapacity =
            SHM_ECAT_RX_FORENSICS_INCIDENT_CAPACITY;

        g_pEtherCatRxForensicsData->Header.SlaveCapacity =
            SHM_ECAT_RX_FORENSICS_SLAVE_CAPACITY;

        DEBUG_PRINT(
            "[ECAT-RX-FORENSICS-SHM] ACTIVE | "
            "Size:%zu B | Incident:%u | Slave:%u | "
            "Publisher:P50 read-only bridge\n",
            sizeof(SHM_ECAT_RxForensicsData),
            static_cast<unsigned int>(
                SHM_ECAT_RX_FORENSICS_INCIDENT_CAPACITY),
            static_cast<unsigned int>(
                SHM_ECAT_RX_FORENSICS_SLAVE_CAPACITY));

        return true;
    }


    void ShutdownEtherCatRxForensicsSharedMemory()
    {
        g_pEtherCatRxForensicsData =
            nullptr;

        if (g_hEtherCatRxForensicsShm != NULL)
        {
            RtCloseHandle(
                g_hEtherCatRxForensicsShm);

            g_hEtherCatRxForensicsShm =
                NULL;

            DEBUG_PRINT(
                "[ECAT-RX-FORENSICS-SHM] Closed.\n");
        }
    }
}


// =====================================================================
// Producer-side Shared Memory accessors
// =====================================================================

SHM_ECAT_DiagData*
GetEtherCatDiagSharedMemoryData()
{
    return
        g_pEtherCatDiagData;
}


SHM_ECAT_ServiceData*
GetEtherCatServiceSharedMemoryData()
{
    return
        g_pEtherCatServiceData;
}


SHM_ECAT_SmDiagData*
GetEtherCatSmDiagSharedMemoryData()
{
    return
        g_pEtherCatSmDiagData;
}


SHM_ECAT_FmmuDiagData*
GetEtherCatFmmuDiagSharedMemoryData()
{
    return
        g_pEtherCatFmmuDiagData;
}


SHM_ECAT_WatchdogDiagData*
GetEtherCatWatchdogDiagSharedMemoryData()
{
    return
        g_pEtherCatWatchdogDiagData;
}


SHM_ECAT_DcQualDiagData*
GetEtherCatDcQualificationDiagSharedMemoryData()
{
    return
        g_pEtherCatDcQualDiagData;
}


SHM_ECAT_DcV1aDiagData*
GetEtherCatDcV1aDiagSharedMemoryData()
{
    return
        g_pEtherCatDcV1aDiagData;
}


SHM_ECAT_RxCorrDiagData*
GetEtherCatRxCorrelationDiagSharedMemoryData()
{
    return
        g_pEtherCatRxCorrDiagData;
}


SHM_ECAT_RxForensicsData*
GetEtherCatRxForensicsSharedMemoryData()
{
    return
        g_pEtherCatRxForensicsData;
}


SHM_EDM_DiagData* GetEDMDiagnosticSharedMemoryData()
{
    return g_pEdmDiagData;
}


// =====================================================================
// SHMManager
// =====================================================================

bool SHMManager::Initialize(
    const std::string& shmName)
{
    if (m_pData != nullptr)
    {
        InitializeEtherCatDiagSharedMemory();

        InitializeEtherCatSmDiagSharedMemory();

        InitializeEtherCatFmmuDiagSharedMemory();

        InitializeEtherCatWatchdogDiagSharedMemory();

        InitializeEtherCatDcQualificationDiagSharedMemory();

        InitializeEtherCatDcV1aDiagSharedMemory();

        InitializeEtherCatRxCorrelationDiagSharedMemory();

        InitializeEtherCatRxForensicsSharedMemory();

        InitializeEtherCatServiceSharedMemory();

        InitializeEDMDiagnosticSharedMemory();
        const std::wstring name(shmName.begin(), shmName.end());
        NCMacroView::Open(name);
        NCMacroWatch::Open(name);
        PlcExtensionPage::Open(name);
        PlcMonitorPage::Open(name);
        HmiNavigationMode::Open(name);
        HmiPlcEdit::Open(name);
        HmiMacroEdit::Open(name);
        HmiCoordinateSetup::Open(name);
        HmiWcs::Open(name);
        HmiHandJog::Open(name);
        HmiMdi::Open(name);
        HmiNcLoad::Open(name);
        HmiElectrode::Open(name);
        HmiMeasure::Open(name);
        (void)NCHoldTelemetry::Initialize();
        (void)NCMachiningTelemetry::Initialize();
        if (!NCExecutionRecordWire::Initialize())
            DEBUG_PRINT("[NC-RECORD] Cannot open execution record mapping.\n");
        InitializeEDMProcessTuningService();
        InitializePositionPidService();
        InitializeEDMConditionService((GlobalConfig::GetInstance().BaseDataDir + "Data\\EDM\\").c_str());

        return true;
    }


    DEBUG_PRINT(
        "[SHM] Initializing Shared Memory: %s\n",
        shmName.c_str());

    DEBUG_PRINT(
        "[SHM] SHM_Data Size: %zu Bytes\n",
        sizeof(SHM_Data));


    std::wstring wName(
        shmName.begin(),
        shmName.end());


    void* pLocation =
        nullptr;


    m_hShm =
        RtCreateSharedMemory(
            PAGE_READWRITE,
            0,
            sizeof(SHM_Data),
            wName.c_str(),
            &pLocation);


    if (
        m_hShm == NULL ||
        pLocation == nullptr)
    {
        DEBUG_PRINT(
            "[SHM] Failed to create "
            "shared memory!\n");

        if (m_hShm != NULL)
        {
            RtCloseHandle(
                m_hShm);

            m_hShm =
                NULL;
        }

        m_pData =
            nullptr;

        return false;
    }


    m_pData =
        static_cast<
        SHM_Data*>(
            pLocation);


    std::memset(
        m_pData,
        0,
        sizeof(SHM_Data));


    DEBUG_PRINT(
        "[SHM] RTX64 Shared Memory "
        "Initialized Successfully!\n");


    InitializeEtherCatDiagSharedMemory();

    InitializeEtherCatSmDiagSharedMemory();

    InitializeEtherCatFmmuDiagSharedMemory();

    InitializeEtherCatWatchdogDiagSharedMemory();

    InitializeEtherCatDcQualificationDiagSharedMemory();

    InitializeEtherCatDcV1aDiagSharedMemory();

    InitializeEtherCatRxCorrelationDiagSharedMemory();

    InitializeEtherCatRxForensicsSharedMemory();

    InitializeEtherCatServiceSharedMemory();

    InitializeEDMDiagnosticSharedMemory();
    NCMacroView::Open(wName);
    NCMacroWatch::Open(wName);
    PlcExtensionPage::Open(wName);
    PlcMonitorPage::Open(wName);
    HmiNavigationMode::Open(wName);
    HmiPlcEdit::Open(wName);
    HmiMacroEdit::Open(wName);
    HmiCoordinateSetup::Open(wName);
    HmiWcs::Open(wName);
    HmiHandJog::Open(wName);
    HmiMdi::Open(wName);
    HmiNcLoad::Open(wName);
    HmiElectrode::Open(wName);
    HmiMeasure::Open(wName);
    (void)NCHoldTelemetry::Initialize();
        (void)NCMachiningTelemetry::Initialize();
    if (!NCExecutionRecordWire::Initialize())
        DEBUG_PRINT("[NC-RECORD] Cannot open execution record mapping.\n");
    InitializeEDMProcessTuningService();
        InitializePositionPidService();
    InitializeEDMConditionService((GlobalConfig::GetInstance().BaseDataDir + "Data\\EDM\\").c_str());


    return true;
}


void SHMManager::Shutdown()
{
    ShutdownPositionPidService();
    ShutdownEDMProcessTuningService();
    PositionAutoTune::ShutdownJobs(); // TUNE01: join analysis before storage teardown.
    ShutdownEDMConditionService();
    NCExecutionRecordWire::Shutdown();
    NCMachiningTelemetry::Shutdown();
    NCHoldTelemetry::Shutdown();
    HmiCoordinateSetup::Close();
    HmiWcs::Close();
    HmiHandJog::Close();
    HmiElectrode::Close();
    HmiMeasure::Close();
    HmiMdi::Close();
    HmiNcLoad::Close();
    PlcExtensionPage::Close();
    PlcMonitorPage::Close();
    HmiNavigationMode::Close();
    HmiPlcEdit::Close();
    HmiMacroEdit::Close();
    NCMacroWatch::Close();
    NCMacroView::Close();
    ShutdownEDMDiagnosticSharedMemory();

    ShutdownEtherCatServiceSharedMemory();

    ShutdownEtherCatRxForensicsSharedMemory();

    ShutdownEtherCatRxCorrelationDiagSharedMemory();

    ShutdownEtherCatDcV1aDiagSharedMemory();

    ShutdownEtherCatDcQualificationDiagSharedMemory();

    ShutdownEtherCatWatchdogDiagSharedMemory();

    ShutdownEtherCatFmmuDiagSharedMemory();

    ShutdownEtherCatSmDiagSharedMemory();

    ShutdownEtherCatDiagSharedMemory();


    if (m_hShm != NULL)
    {
        RtCloseHandle(
            m_hShm);

        m_hShm =
            NULL;

        m_pData =
            nullptr;

        DEBUG_PRINT(
            "[SHM] Shared Memory Closed.\n");
    }
}
