#pragma once

#include "EDMProcessProfile.h"
#include "AlarmManager.h"
#include <cmath>
#include <fstream>
#include <limits>
#include <locale>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

// Startup/worker thread only. No file access or allocation is allowed in the RT owner.
namespace EDMProcessConfigIO
{
    static const std::size_t MaximumFileBytes = 65536U;
    static const std::size_t MaximumLineBytes = 2048U;
    static const std::size_t MaximumLines = 512U;

    struct Diagnostic
    {
        int alarmCode = 0;
        std::string path;
        std::size_t line = 0U;
        std::string key;
        std::string reason;

        std::string ToString() const
        {
            std::ostringstream text;
            text.imbue(std::locale::classic());
            text << path;
            if (line != 0U) text << ':' << line;
            if (!key.empty()) text << " [" << key << ']';
            if (!reason.empty()) text << ": " << reason;
            return text.str();
        }
    };

    namespace Detail
    {
        enum class DocumentKind { Process, DischargeGain, FlushGain };
        enum class Kind { Unsigned, Boolean, Real, Mode };
        struct Rule
        {
            std::string name;
            Kind kind = Kind::Real;
            double* real = nullptr;
            std::uint32_t* integer = nullptr;
            bool* boolean = nullptr;
            EDM20::ProcessMode* mode = nullptr;
            double minimum = 0.0;
            double maximum = (std::numeric_limits<double>::max)();
            bool exclusiveMinimum = false;
            bool found = false;
            std::size_t line = 0U;
        };

        inline std::string Trim(const std::string& text)
        {
            const std::size_t first = text.find_first_not_of(" \t\r");
            if (first == std::string::npos) return std::string();
            return text.substr(first, text.find_last_not_of(" \t\r") - first + 1U);
        }

        inline bool Fail(Diagnostic& diagnostic, const std::string& path,
            std::size_t line, const std::string& key, int alarmCode, const std::string& reason)
        {
            diagnostic.alarmCode = alarmCode;
            diagnostic.path = path;
            diagnostic.line = line;
            diagnostic.key = key;
            diagnostic.reason = reason;
            return false;
        }

        inline void AddReal(std::vector<Rule>& rules, const std::string& name, double& target,
            double minimum = 0.0, bool exclusiveMinimum = false,
            double maximum = (std::numeric_limits<double>::max)())
        {
            Rule rule;
            rule.name = name;
            rule.real = &target;
            rule.minimum = minimum;
            rule.maximum = maximum;
            rule.exclusiveMinimum = exclusiveMinimum;
            rules.push_back(rule);
        }

        inline void AddUnsigned(std::vector<Rule>& rules, const std::string& name,
            std::uint32_t& target, std::uint32_t minimum = 0U,
            std::uint32_t maximum = (std::numeric_limits<std::uint32_t>::max)())
        {
            Rule rule;
            rule.name = name;
            rule.kind = Kind::Unsigned;
            rule.integer = &target;
            rule.minimum = static_cast<double>(minimum);
            rule.maximum = static_cast<double>(maximum);
            rules.push_back(rule);
        }

        inline void AddBoolean(std::vector<Rule>& rules, const std::string& name, bool& target)
        {
            Rule rule;
            rule.name = name;
            rule.kind = Kind::Boolean;
            rule.boolean = &target;
            rules.push_back(rule);
        }

        inline std::vector<Rule> MakeRules(EDM20::ProcessProfile& profile, DocumentKind document)
        {
            std::vector<Rule> rules;
            rules.reserve(128U);
            AddUnsigned(rules, "Profile.SchemaVersion", profile.schemaVersion, 2U, 2U);
            AddUnsigned(rules, "Profile.Revision", profile.revision, 1U);
            AddUnsigned(rules, "Profile.MachineProfileId", profile.machineProfileId, 1U);
            if (document != DocumentKind::Process)
            {
                for (unsigned axis = 0U; axis != 8U; ++axis)
                {
                    EDM20::AxisGainProfile& gain = document == DocumentKind::DischargeGain ?
                        profile.axisGains.discharge[axis] : profile.axisGains.flush[axis];
                    const std::string name = "Axis" + std::string(1U, static_cast<char>('0' + axis)) + ".";
                    AddBoolean(rules, name + "InheritCnc", gain.inheritCnc);
                    AddReal(rules, name + "Kp", gain.custom.Kp);
                    AddReal(rules, name + "Ki", gain.custom.Ki);
                    AddReal(rules, name + "Kd", gain.custom.Kd);
                    AddReal(rules, name + "Kvff", gain.custom.Kvff);
                }
                return rules;
            }
            Rule mode;
            mode.name = "Profile.Mode";
            mode.kind = Kind::Mode;
            mode.mode = &profile.mode;
            rules.push_back(mode);
            for (unsigned index = 0U; index != 3U; ++index)
            {
                const std::string number(1U, static_cast<char>('1' + index));
                AddReal(rules, "Servo.PositiveGain" + number, profile.servo.positiveGain[index]);
                AddReal(rules, "Servo.NegativeGain" + number, profile.servo.negativeGain[index]);
            }
            for (unsigned index = 0U; index != 2U; ++index)
            {
                const std::string number(1U, static_cast<char>('1' + index));
                AddReal(rules, "Servo.PositiveBreak" + number + "V", profile.servo.positiveBreakV[index], 0.0, true);
                AddReal(rules, "Servo.NegativeBreak" + number + "V", profile.servo.negativeBreakV[index], 0.0, true);
            }
            AddReal(rules, "Servo.CuttingScaleMmPerVoltMin", profile.servo.cuttingScaleMmPerVoltMin, 0.001);
            AddReal(rules, "Servo.OrbitScaleMmPerVoltMin", profile.orbitScaleMmPerVoltMin, 0.001);
            AddReal(rules, "VectorOrbit.AxialLayerStepMm", profile.vectorAxialLayerStepMm, 0.0, true);
            AddReal(rules, "Servo.MaxFeedMmPerMin", profile.servo.maxFeedMmPerMin, 0.0, true);
            AddReal(rules, "Servo.MaxRetreatMmPerMin", profile.servo.maxRetreatMmPerMin, 0.0, true);
            AddBoolean(rules, "Servo.LimitsConfirmed", profile.servo.limitsConfirmed);
            AddReal(rules, "Servo.DeadbandV", profile.servo.deadbandV);
            AddBoolean(rules, "ShortCircuit.IdleEnabled", profile.servo.shortIdleEnabled);
            AddReal(rules, "ShortCircuit.IdleThresholdV", profile.servo.shortIdleV);
            AddBoolean(rules, "ShortCircuit.MachiningEnabled", profile.servo.shortMachiningEnabled);
            AddReal(rules, "ShortCircuit.MachiningThresholdV", profile.servo.shortMachiningV);
            AddUnsigned(rules, "ShortCircuit.EnterMs", profile.servo.shortEnterMs);
            AddUnsigned(rules, "ShortCircuit.ExitMs", profile.servo.shortExitMs);
            AddReal(rules, "ShortCircuit.HysteresisV", profile.servo.shortHysteresisV);
            AddReal(rules, "ShortCircuit.RetreatMmPerMin", profile.servo.shortRetreatMmPerMin);
            AddUnsigned(rules, "ShortCircuit.RetreatBoundaryTimeoutMs", profile.shortRetreatBoundaryTimeoutMs, 0U, 600000U);
            AddUnsigned(rules, "Communication.MaxMissedPdoCycles", profile.maxMissedPdoCycles,
                0U, EDM20::MaximumMissedPdoCycles);
            AddReal(rules, "Flush.FinalApproachMmPerMin", profile.flush.finalApproachMmPerMin, 0.0, true);
            AddReal(rules, "Flush.CenterRetractMmPerMin", profile.flush.centerRetractMmPerMin, 0.0, true);
            AddReal(rules, "Flush.MainRetractMmPerMin", profile.flush.mainRetractMmPerMin, 0.0, true);
            AddReal(rules, "Flush.CenterReturnMmPerMin", profile.flush.centerReturnMmPerMin, 0.0, true);
            AddReal(rules, "Flush.MainReturnMmPerMin", profile.flush.mainReturnMmPerMin, 0.0, true);
            AddReal(rules, "Flush.PathRetractMmPerMin", profile.flush.pathRetractMmPerMin, 0.0, true);
            AddReal(rules, "Flush.InitialSlowMmPerMin", profile.flush.initialSlowMmPerMin, 0.0, true);
            AddReal(rules, "Flush.ManualReturnMmPerMin", profile.flush.manualReturnMmPerMin, 0.0, true);
            AddReal(rules, "Flush.FinalApproachDistanceMm", profile.flush.finalApproachDistanceMm);
            AddReal(rules, "Flush.PathDistanceMm", profile.flush.pathDistanceMm);
            AddReal(rules, "Flush.InitialSlowDistanceMm", profile.flush.initialSlowDistanceMm);
            AddReal(rules, "Flush.AccelerationTimeSeconds", profile.flush.accelerationTimeSeconds);
            AddReal(rules, "Flush.DecelerationTimeSeconds", profile.flush.decelerationTimeSeconds);
            AddReal(rules, "Flush.SettleTimeSeconds", profile.flush.settleTimeSeconds);
            for(unsigned axis=0U;axis<6U;++axis) {
                const std::string name="Flush."+std::string(1U,"XYZCUV"[axis]);
                AddReal(rules,name+"AccelerationTimeSeconds",profile.flush.axisAccelerationTimeSeconds[axis]);
                AddReal(rules,name+"DecelerationTimeSeconds",profile.flush.axisDecelerationTimeSeconds[axis]);
            }
            // Optional native EDM ceilings. For signed EDM, zero/missing adds
            // no mode acceleration cap; positive values are independent of
            // G00/Stop times. MAX_Speed and coordinated geometry still apply.
            for(unsigned axis=0U;axis<6U;++axis) {
                const std::string name="MachiningAxisLimits."+std::string(1U,"XYZCUV"[axis]);
                AddReal(rules,name+"MaxAcceleration",profile.flush.axisModeLimits.machiningAcceleration[axis]);
                AddReal(rules,name+"MaxDeceleration",profile.flush.axisModeLimits.machiningDeceleration[axis]);
            }
            for(unsigned axis=0U;axis<6U;++axis) {
                const std::string name="FlushAxisLimits."+std::string(1U,"XYZCUV"[axis]);
                AddReal(rules,name+"MaxAcceleration",profile.flush.axisModeLimits.flushAcceleration[axis]);
                AddReal(rules,name+"MaxDeceleration",profile.flush.axisModeLimits.flushDeceleration[axis]);
            }
            // EDM386: optional independent E5 GAP-voltage qualification. Old
            // schema-2 documents retain Mode0 and the profile's initial values.
            AddUnsigned(rules,"E5WorkTimer.Mode",profile.e5WorkTimer.mode,0U,1U);
            AddReal(rules,"E5WorkTimer.GapLowVoltageV",profile.e5WorkTimer.gapLowVoltageV);
            AddReal(rules,"E5WorkTimer.GapHighVoltageV",profile.e5WorkTimer.gapHighVoltageV);
            AddUnsigned(rules,"E5WorkTimer.GapFilterTimeMs",profile.e5WorkTimer.gapFilterTimeMs);
            AddUnsigned(rules,"E5WorkTimer.StartConfirmTimeMs",profile.e5WorkTimer.startConfirmTimeMs);
            AddUnsigned(rules,"E5WorkTimer.AbnormalGapPauseTimeMs",profile.e5WorkTimer.abnormalGapPauseTimeMs);
            return rules;
        }

        inline bool IsDecimalReal(const std::string& value)
        {
            if (value.empty()) return false;
            std::size_t cursor = 0U;
            if (value[cursor] == '+' || value[cursor] == '-') ++cursor;
            bool digits = false;
            while (cursor < value.size() && value[cursor] >= '0' && value[cursor] <= '9') { ++cursor; digits = true; }
            if (cursor < value.size() && value[cursor] == '.')
            {
                ++cursor;
                while (cursor < value.size() && value[cursor] >= '0' && value[cursor] <= '9') { ++cursor; digits = true; }
            }
            if (!digits) return false;
            if (cursor < value.size() && (value[cursor] == 'e' || value[cursor] == 'E'))
            {
                ++cursor;
                if (cursor < value.size() && (value[cursor] == '+' || value[cursor] == '-')) ++cursor;
                const std::size_t exponentStart = cursor;
                while (cursor < value.size() && value[cursor] >= '0' && value[cursor] <= '9') ++cursor;
                if (cursor == exponentStart) return false;
            }
            return cursor == value.size();
        }

        inline bool Assign(Rule& rule, const std::string& value, int& alarmCode, std::string& reason)
        {
            if (rule.kind == Kind::Mode)
            {
                if (value != "SHADOW_ONLY") { alarmCode = AlarmManager::EDM_CFG_PROCESS_MODE; reason = "only SHADOW_ONLY is supported by schema 2"; return false; }
                *rule.mode = EDM20::ProcessMode::ShadowOnly;
                return true;
            }
            if (rule.kind == Kind::Boolean)
            {
                if (value != "0" && value != "1") { alarmCode = AlarmManager::EDM_CFG_FLAG_VALUE; reason = "expected 0 or 1"; return false; }
                *rule.boolean = value == "1";
                return true;
            }
            double number = 0.0;
            if (rule.kind == Kind::Unsigned)
            {
                if (value.empty()) { alarmCode = AlarmManager::EDM_CFG_MISSING_INTEGER; reason = "missing unsigned integer"; return false; }
                std::uint32_t integer = 0U;
                for (std::size_t cursor = 0U; cursor < value.size(); ++cursor)
                {
                    if (value[cursor] < '0' || value[cursor] > '9') { alarmCode = AlarmManager::EDM_CFG_INVALID_INTEGER; reason = "expected an unsigned decimal integer"; return false; }
                    const std::uint32_t digit = static_cast<std::uint32_t>(value[cursor] - '0');
                    if (integer > ((std::numeric_limits<std::uint32_t>::max)() - digit) / 10U)
                    { alarmCode = AlarmManager::EDM_CFG_INTEGER_OVERFLOW; reason = "unsigned integer overflow"; return false; }
                    integer = integer * 10U + digit;
                }
                if (rule.name == "Profile.SchemaVersion" && integer != 2U)
                { alarmCode = AlarmManager::EDM_CFG_SCHEMA; reason = "unsupported schema; expected SchemaVersion=2 with mm-based units and separate gain files"; return false; }
                number = static_cast<double>(integer);
                if (number < rule.minimum || number > rule.maximum) { alarmCode = AlarmManager::EDM_CFG_INTEGER_RANGE; reason = "integer is outside the permitted range"; return false; }
                *rule.integer = integer;
                return true;
            }
            if (!IsDecimalReal(value)) { alarmCode = AlarmManager::EDM_CFG_DECIMAL; reason = "expected a finite decimal number without a unit suffix"; return false; }
            std::istringstream parser(value);
            parser.imbue(std::locale::classic());
            parser >> number;
            if (!parser || !parser.eof() || !std::isfinite(number)) { alarmCode = AlarmManager::EDM_CFG_NOT_REPRESENTABLE; reason = "number is non-finite or cannot be represented"; return false; }
            if (number == 0.0)
            {
                // Reject nonzero decimal input silently rounded to zero.
                const std::size_t exponent = value.find_first_of("eE");
                const std::size_t end = exponent == std::string::npos ? value.size() : exponent;
                for (std::size_t cursor = 0U; cursor < end; ++cursor)
                    if (value[cursor] >= '1' && value[cursor] <= '9')
                    { alarmCode = AlarmManager::EDM_CFG_UNDERFLOW; reason = "nonzero number underflows the numeric representation"; return false; }
            }
            if (number < rule.minimum || number > rule.maximum || (rule.exclusiveMinimum && number == rule.minimum))
            { alarmCode = AlarmManager::EDM_CFG_REAL_RANGE; reason = "number is outside the permitted range"; return false; }
            *rule.real = number;
            return true;
        }
    }

    // Transactional: out changes only after every key and cross-field rule passes.
    inline bool ParseDocument(const std::string& text, const std::string& path,
        EDM20::ProcessProfile& out, Diagnostic& diagnostic, Detail::DocumentKind document)
    {
        if (text.size() > MaximumFileBytes) return Detail::Fail(diagnostic, path, 0U, "", AlarmManager::EDM_CFG_FILE_SIZE, "file exceeds 65536 bytes");
        if (text.find('\0') != std::string::npos) return Detail::Fail(diagnostic, path, 0U, "", AlarmManager::EDM_CFG_NUL, "NUL byte is not permitted");
        EDM20::ProcessProfile candidate;
        std::vector<Detail::Rule> rules = Detail::MakeRules(candidate, document);
        std::map<std::string, std::size_t> lookup;
        std::set<std::string> sections;
        std::set<std::string> seenSections;
        for (std::size_t index = 0U; index < rules.size(); ++index)
        {
            lookup[rules[index].name] = index;
            sections.insert(rules[index].name.substr(0U, rules[index].name.rfind('.')));
        }
        const bool hasBom = text.size() >= 3U && static_cast<unsigned char>(text[0]) == 0xEFU &&
            static_cast<unsigned char>(text[1]) == 0xBBU && static_cast<unsigned char>(text[2]) == 0xBFU;
        std::istringstream lines(hasBom ? text.substr(3U) : text);
        std::string section;
        std::string line;
        std::size_t lineNumber = 0U;
        while (std::getline(lines, line))
        {
            ++lineNumber;
            if (lineNumber > MaximumLines) return Detail::Fail(diagnostic, path, lineNumber, "", AlarmManager::EDM_CFG_FILE_LINES, "file exceeds 512 lines");
            if (line.size() > MaximumLineBytes) return Detail::Fail(diagnostic, path, lineNumber, "", AlarmManager::EDM_CFG_LINE_LENGTH, "line exceeds 2048 bytes");
            for (std::size_t index = 0U; index < line.size(); ++index)
            {
                const unsigned char ch = static_cast<unsigned char>(line[index]);
                if ((ch < 32U && ch != '\t' && ch != '\r') || ch == 127U)
                    return Detail::Fail(diagnostic, path, lineNumber, "", AlarmManager::EDM_CFG_CONTROL_BYTE, "control character is not permitted");
            }
            const std::size_t comment = line.find_first_of(";#");
            line = Detail::Trim(line.substr(0U, comment));
            if (line.empty()) continue;
            if (line[0] == '[')
            {
                if (line.size() < 3U || line[line.size() - 1U] != ']')
                    return Detail::Fail(diagnostic, path, lineNumber, "", AlarmManager::EDM_CFG_SECTION_HEADER, "malformed section header");
                section = Detail::Trim(line.substr(1U, line.size() - 2U));
                if (sections.find(section) == sections.end()) return Detail::Fail(diagnostic, path, lineNumber, section, AlarmManager::EDM_CFG_UNKNOWN_SECTION, "unknown section");
                if (!seenSections.insert(section).second) return Detail::Fail(diagnostic, path, lineNumber, section, AlarmManager::EDM_CFG_DUPLICATE_SECTION, "duplicate section");
                continue;
            }
            const std::size_t equals = line.find('=');
            if (equals == std::string::npos || line.find('=', equals + 1U) != std::string::npos)
                return Detail::Fail(diagnostic, path, lineNumber, section, AlarmManager::EDM_CFG_ASSIGNMENT, "expected exactly one key=value assignment");
            const std::string key = Detail::Trim(line.substr(0U, equals));
            const std::string name = section.empty() ? key : section + '.' + key;
            if (section.empty()) return Detail::Fail(diagnostic, path, lineNumber, name, AlarmManager::EDM_CFG_BEFORE_SECTION, "key appears before a section");
            if (name == "Servo.CuttingScaleUmPerVoltMin")
                return Detail::Fail(diagnostic, path, lineNumber, name,
                    AlarmManager::EDM_CFG_OBSOLETE_UNIT, "obsolete key; use CuttingScaleMmPerVoltMin in mm/(V*min) after explicit unit conversion");
            const std::map<std::string, std::size_t>::const_iterator entry = lookup.find(name);
            if (entry == lookup.end()) return Detail::Fail(diagnostic, path, lineNumber, name, AlarmManager::EDM_CFG_UNKNOWN_KEY, "unknown key (names are case-sensitive)");
            Detail::Rule& rule = rules[entry->second];
            if (rule.found) return Detail::Fail(diagnostic, path, lineNumber, name, AlarmManager::EDM_CFG_DUPLICATE_KEY, "duplicate key");
            std::string reason;
            int alarmCode = AlarmManager::EDM_PROCESS_CONFIG_INVALID;
            if (!Detail::Assign(rule, Detail::Trim(line.substr(equals + 1U)), alarmCode, reason))
                return Detail::Fail(diagnostic, path, lineNumber, name, alarmCode, reason);
            rule.found = true;
            rule.line = lineNumber;
        }
        // An older complete schema-2 document has neither E5 ramp key and
        // retains the frozen parent ramp in both directions. A partial new
        // pair is an authoring error, never an implicit per-file default.
        if (document == Detail::DocumentKind::Process)
        {
            const Detail::Rule& acceleration = rules[lookup["Flush.AccelerationTimeSeconds"]];
            const Detail::Rule& deceleration = rules[lookup["Flush.DecelerationTimeSeconds"]];
            if (acceleration.found != deceleration.found)
                return Detail::Fail(diagnostic, path, lineNumber + 1U,
                    acceleration.found ? deceleration.name : acceleration.name,
                    AlarmManager::EDM_CFG_FLUSH_RAMP_PAIR, "flush acceleration and deceleration keys must both be present or both absent");
            for(unsigned axis=0U;axis<6U;++axis) {
                const std::string prefix="Flush."+std::string(1U,"XYZCUV"[axis]);
                const Detail::Rule& a=rules[lookup[prefix+"AccelerationTimeSeconds"]];
                const Detail::Rule& d=rules[lookup[prefix+"DecelerationTimeSeconds"]];
                if(a.found!=d.found)return Detail::Fail(diagnostic,path,lineNumber+1U,
                    a.found?d.name:a.name,AlarmManager::EDM_CFG_AXIS_RAMP_PAIR, "each axis flush acceleration and deceleration pair must both be present or both absent");
                if(a.found)candidate.flush.axisRampMask=static_cast<std::uint8_t>(candidate.flush.axisRampMask|(1U<<axis));
            }
        }
        for (std::size_t index = 0U; index < rules.size(); ++index)
            if (!rules[index].found) {
                // EDM339: an older schema-2 file retains its own cutting
                // scale as the orbit starting value, never an unrelated default.
                if (document == Detail::DocumentKind::Process && rules[index].name == "Servo.OrbitScaleMmPerVoltMin")
                    candidate.orbitScaleMmPerVoltMin = candidate.servo.cuttingScaleMmPerVoltMin;
                else if (document == Detail::DocumentKind::Process &&
                    (rules[index].name.compare(0U,20U,"MachiningAxisLimits.")==0 ||
                     rules[index].name.compare(0U,16U,"FlushAxisLimits.")==0 ||
                     rules[index].name.compare(0U,12U,"E5WorkTimer.")==0 ||
                     rules[index].name == "Communication.MaxMissedPdoCycles" ||
                     rules[index].name == "VectorOrbit.AxialLayerStepMm" ||
                     rules[index].name == "ShortCircuit.RetreatBoundaryTimeoutMs"))
                    continue;
                else if (document == Detail::DocumentKind::Process &&
                    (rules[index].name == "Flush.AccelerationTimeSeconds" ||
                        rules[index].name == "Flush.DecelerationTimeSeconds" || rules[index].name == "Flush.SettleTimeSeconds" ||
                        rules[index].name == "Flush.XAccelerationTimeSeconds" || rules[index].name == "Flush.XDecelerationTimeSeconds" ||
                        rules[index].name == "Flush.YAccelerationTimeSeconds" || rules[index].name == "Flush.YDecelerationTimeSeconds" ||
                        rules[index].name == "Flush.ZAccelerationTimeSeconds" || rules[index].name == "Flush.ZDecelerationTimeSeconds" ||
                        rules[index].name == "Flush.CAccelerationTimeSeconds" || rules[index].name == "Flush.CDecelerationTimeSeconds" ||
                        rules[index].name == "Flush.UAccelerationTimeSeconds" || rules[index].name == "Flush.UDecelerationTimeSeconds" ||
                        rules[index].name == "Flush.VAccelerationTimeSeconds" || rules[index].name == "Flush.VDecelerationTimeSeconds"))
                    continue;
                else return Detail::Fail(diagnostic, path, lineNumber + 1U, rules[index].name, AlarmManager::EDM_CFG_MISSING_KEY, "required key is missing");
            }
        candidate.servo.revision = candidate.revision;
        if (candidate.servo.positiveBreakV[1] <= candidate.servo.positiveBreakV[0])
            return Detail::Fail(diagnostic, path, rules[lookup["Servo.PositiveBreak2V"]].line,
                "Servo.PositiveBreak2V", AlarmManager::EDM_CFG_BREAK_ORDER, "second P breakpoint must exceed the first");
        if (candidate.servo.negativeBreakV[1] <= candidate.servo.negativeBreakV[0])
            return Detail::Fail(diagnostic, path, rules[lookup["Servo.NegativeBreak2V"]].line,
                "Servo.NegativeBreak2V", AlarmManager::EDM_CFG_N_BREAK_ORDER, "second N breakpoint must exceed the first");
        if (candidate.servo.deadbandV >= candidate.servo.positiveBreakV[0] ||
            candidate.servo.deadbandV >= candidate.servo.negativeBreakV[0])
            return Detail::Fail(diagnostic, path, rules[lookup["Servo.DeadbandV"]].line,
                "Servo.DeadbandV", AlarmManager::EDM_CFG_DEADBAND, "deadband must be smaller than both first breakpoints");
        if (!std::isfinite(candidate.servo.shortIdleV + candidate.servo.shortHysteresisV) ||
            !std::isfinite(candidate.servo.shortMachiningV + candidate.servo.shortHysteresisV))
            return Detail::Fail(diagnostic, path, rules[lookup["ShortCircuit.HysteresisV"]].line,
                "ShortCircuit.HysteresisV", AlarmManager::EDM_CFG_HYSTERESIS, "threshold plus hysteresis must remain finite");
        if(!EDM386E5::Valid(candidate.e5WorkTimer))
            return Detail::Fail(diagnostic,path,0U,"E5WorkTimer",AlarmManager::EDM_CFG_E5_TIMER, "invalid E5 timer mode, voltage range or time setting");
        if (!EDM20::ValidateProcessProfile(candidate))
            return Detail::Fail(diagnostic, path, 0U, "Profile", AlarmManager::EDM_CFG_PROFILE_VALIDATION, "profile cross-field validation failed");
        out = candidate;
        diagnostic = Diagnostic();
        return true;
    }

    inline bool LoadDocument(const std::string& path, EDM20::ProcessProfile& out, Diagnostic& diagnostic,
        Detail::DocumentKind document)
    {
        std::ifstream input(path.c_str(), std::ios::in | std::ios::binary);
        if (!input.is_open()) {
            const int code = document == Detail::DocumentKind::Process ? AlarmManager::EDM_CFG_OPEN_PROCESS :
                document == Detail::DocumentKind::DischargeGain ? AlarmManager::EDM_CFG_OPEN_DISCHARGE_GAIN : AlarmManager::EDM_CFG_OPEN_FLUSH_GAIN;
            return Detail::Fail(diagnostic, path, 0U, "", code, "cannot open file; no defaults were written");
        }
        std::string text(MaximumFileBytes + 1U, '\0');
        input.read(&text[0], static_cast<std::streamsize>(text.size()));
        const std::streamsize count = input.gcount();
        if (input.bad()) return Detail::Fail(diagnostic, path, 0U, "", AlarmManager::EDM_CFG_FILE_READ, "file read failed");
        text.resize(static_cast<std::size_t>(count));
        return ParseDocument(text, path, out, diagnostic, document);
    }

    // Process-only helpers deliberately never load dedicated axis-gain files.
    inline bool ParseText(const std::string& text, const std::string& path,
        EDM20::ProcessProfile& out, Diagnostic& diagnostic)
    { return ParseDocument(text, path, out, diagnostic, Detail::DocumentKind::Process); }

    inline bool LoadFile(const std::string& path, EDM20::ProcessProfile& out, Diagnostic& diagnostic)
    { return LoadDocument(path, out, diagnostic, Detail::DocumentKind::Process); }

    inline std::string BundlePath(const std::string& directory, const char* name)
    {
        if (directory.empty()) return std::string(name);
        const char last = directory[directory.size() - 1U];
        return directory + ((last == '/' || last == '\\') ? "" : "/") + name;
    }

    // All three files must form one coherent identity. Commit the full profile
    // only after every file passes; failure leaves the caller's profile intact.
    inline bool LoadBundle(const std::string& directory, EDM20::ProcessProfile& out,
        Diagnostic& diagnostic)
    {
        EDM20::ProcessProfile candidate;
        if (!LoadFile(BundlePath(directory, "EDMProcessConfig.ini"), candidate, diagnostic)) return false;
        const char* names[2] = { "EDMDischargeAxisGain.ini", "EDMFlushAxisGain.ini" };
        for (unsigned bank = 0U; bank < 2U; ++bank)
        {
            EDM20::ProcessProfile gain;
            const std::string path = BundlePath(directory, names[bank]);
            const Detail::DocumentKind document = bank == 0U ?
                Detail::DocumentKind::DischargeGain : Detail::DocumentKind::FlushGain;
            if (!LoadDocument(path, gain, diagnostic, document)) return false;
            if (gain.machineProfileId != candidate.machineProfileId)
                return Detail::Fail(diagnostic, path, 0U, "Profile.MachineProfileId", AlarmManager::EDM_CFG_MACHINE_MISMATCH, "bundle identity does not match EDMProcessConfig.ini");
            if (gain.revision != candidate.revision)
                return Detail::Fail(diagnostic, path, 0U, "Profile.Revision", AlarmManager::EDM_CFG_REVISION_MISMATCH, "bundle revision does not match EDMProcessConfig.ini");
            if (bank == 0U) candidate.axisGains.discharge = gain.axisGains.discharge;
            else candidate.axisGains.flush = gain.axisGains.flush;
        }
        if (!EDM20::ValidateProcessProfile(candidate))
            return Detail::Fail(diagnostic, directory, 0U, "Profile", AlarmManager::EDM_CFG_BUNDLE_VALIDATION, "combined bundle validation failed");
        out = candidate;
        diagnostic = Diagnostic();
        return true;
    }

    inline bool LoadFile(const std::string& path, EDM20::ProcessProfile& out, std::string& diagnostic)
    {
        Diagnostic detail;
        const bool loaded = LoadFile(path, out, detail);
        diagnostic = loaded ? std::string() : detail.ToString();
        return loaded;
    }
}
