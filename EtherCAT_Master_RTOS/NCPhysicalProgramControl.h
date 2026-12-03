#pragma once

#include "NCProgramCache.h"
#include "MacroParser.h"
#include <algorithm>
#include <array>
#include <limits>

// A confirmed physical program accepts standalone data/control rows only.
// No macro expression constructs a motion word or selects a computed destination.
namespace NCPhysicalProgramControl
{
    constexpr unsigned Capacity = 96U; // existing bounded physical suffix preflight

    inline bool TargetLabel(const NCParsedBlock& p, int& label) noexcept
    {
        return p.controlType == NCParsedControlType::GOTO &&
            NCExecutionRangeMarker::ReadUnsigned(p.gotoStatement.targetExpression,
                (std::numeric_limits<int>::max)(), label);
    }

    // Computed once when building the immutable cache, never in a servo cycle.
    inline bool CheckSyntax(const NCParsedBlock& p)
    {
        if (p.controlType == NCParsedControlType::NONE || p.error != NCParseError::NONE || p.isBlockSkip || p.gCount || p.mCount ||
            p.duplicateAddressMask) return false;
        int label = 0;
        if (p.has('N') && !GCodeParser::TryExtractLiteralSequenceNumber(p, label)) return false;
        for (char w = 'A'; w <= 'Z'; ++w)
            if (w != 'N' && p.has(w)) return false;
        switch (p.controlType)
        {
        case NCParsedControlType::ASSIGNMENT:
            return (p.assignment.prefix == '#' || p.assignment.prefix == '@') &&
                MacroParser::IsValidSyntax(p.assignment.indexExpression) &&
                MacroParser::IsValidSyntax(p.assignment.valueExpression);
        case NCParsedControlType::GOTO:
            return TargetLabel(p, label) && (!p.gotoStatement.conditional ||
                MacroParser::IsValidSyntax(p.gotoStatement.conditionExpression));
        case NCParsedControlType::PLC_WRITE:
        case NCParsedControlType::PLC_WAIT:
            return true; // parser already validated all operands and the complete expression
        default:
            return false;
        }
    }

    inline bool LabelOnly(const NCParsedBlock& p) noexcept
    {
        int label = 0;
        if (p.error != NCParseError::NONE || p.controlType != NCParsedControlType::NONE ||
            p.isBlockSkip || p.dependsOnMacroState || p.gCount || p.mCount ||
            p.duplicateAddressMask || !GCodeParser::TryExtractLiteralSequenceNumber(p, label)) return false;
        for (char w = 'A'; w <= 'Z'; ++w)
            if (w != 'N' && p.has(w)) return false;
        return true;
    }

    inline bool End(const NCParsedBlock& p) noexcept
    {
        if (p.error != NCParseError::NONE || p.controlType != NCParsedControlType::NONE ||
            p.isBlockSkip || p.dependsOnMacroState || p.duplicateAddressMask || p.gCount ||
            p.mCount != 1) return false;
        int m = 0;
        if (!NCExecutionRangeMarker::ReadUnsigned(p.mExpressions[0], 30, m) || m != 30) return false;
        int label = 0;
        if (p.has('N') && !GCodeParser::TryExtractLiteralSequenceNumber(p, label)) return false;
        for (char w = 'A'; w <= 'Z'; ++w)
            if (w != 'N' && p.has(w)) return false;
        return true;
    }

    struct Branches
    {
        struct Row { int pc, group, target; bool fallThrough; };
        std::array<Row,Capacity> rows{};
        unsigned size = 0, group = 0;
        bool containsBranch = false;

        bool Append(const NCProgramCache& cache, int pc, const NCParsedBlock& p) noexcept
        {
            if (size == Capacity) return false;
            int target = -1;
            if (p.controlType == NCParsedControlType::GOTO)
            {
                int label = 0;
                if (!TargetLabel(p, label) || !cache.TryFindSequence(label,target)) return false;
                containsBranch = true;
            }
            rows[size++] = {pc,static_cast<int>(group),target,target<0 || p.gotoStatement.conditional};
            return true;
        }

        // A branch cannot skip/replay a range boundary, M00, spindle switch,
        // G34/G35 or HOLD declaration. The terminal M30 may be a target.
        void FenceLast() noexcept { rows[size-1].group = -1; ++group; }

        bool CanFinish() const noexcept
        {
            if (!size) return false;
            if (!containsBranch) return true;
            std::array<unsigned,Capacity> targetRows{};
            std::array<bool,Capacity> reachesEnd{};
            for (unsigned i=0; i<size; ++i)
            {
                targetRows[i]=size;
                const auto& r=rows[i];
                if (r.target < 0) continue;
                const auto end=rows.begin()+size;
                const auto it=std::lower_bound(rows.begin(),end,r.target,
                    [](const Row& entry,int pc){return entry.pc < pc;});
                if(it==end || it->pc!=r.target || it->group!=r.group) return false;
                targetRows[i]=static_cast<unsigned>(it-rows.begin());
            }
            reachesEnd[size-1]=true;
            for (unsigned pass=0; pass<size; ++pass)
            {
                bool changed=false;
                for (unsigned i=size-1; i>0;)
                {
                    --i;
                    if (reachesEnd[i]) continue;
                    if ((rows[i].fallThrough && reachesEnd[i+1]) ||
                        (targetRows[i]<size && reachesEnd[targetRows[i]]))
                    {
                        reachesEnd[i]=true;
                        changed=true;
                    }
                }
                if (!changed) break;
            }
            return std::all_of(reachesEnd.begin(),reachesEnd.begin()+size,[](bool v){return v;});
        }
    };

    inline int FirstExecutableShape(const NCProgramCache& cache,int first) noexcept
    {
        for (unsigned n=0;n<Capacity;++n)
        {
            const int pc=cache.FirstNonMarkerPC(first);
            const auto* row=cache.TryGetLine(pc);
            if (!row || !(row->physicalControl || row->parsedBlock.isEmpty || LabelOnly(row->parsedBlock)))
                return pc;
            first=pc+1;
        }
        return -1;
    }

    inline bool SingleG76FollowsStop(const NCProgramCache& cache,int first,int target) noexcept
    {
        // Keep existing marker adjacency. The cached comment path cannot
        // traverse the controls accepted by a full program preflight.
        return first>=0 && target>=first && cache.TryGetLine(target) &&
            (target==cache.FirstNonMarkerPC(first) || target==cache.FirstSingleG76CandidatePC(first));
    }

    inline bool Scoped(const NCProgramCache& cache,int first,int terminal,int pc) noexcept
    {
        const auto* row=cache.TryGetLine(pc);
        return first>=0 && pc>=first && pc<terminal && row && row->physicalControl;
    }

    inline bool SupportsOnlyControls(const NCProgramCache& cache) noexcept
    {
        if (cache.Empty() || cache.Size()>Capacity) return false;
        Branches branch;
        bool ended=false;
        for (int i=0;i<static_cast<int>(cache.Size());++i)
        {
            const auto* row=cache.TryGetLine(i);
            if (!row || row->parsedBlock.error!=NCParseError::NONE || row->parsedBlock.isBlockSkip) return false;
            const auto& p=row->parsedBlock;
            if (ended) { if (!p.isEmpty) return false; continue; }
            if (!row->physicalControl && !p.isEmpty && !LabelOnly(p) && !End(p)) return false;
            if (!branch.Append(cache,i,p)) return false;
            ended=End(p);
        }
        return ended && branch.CanFinish();
    }
}
