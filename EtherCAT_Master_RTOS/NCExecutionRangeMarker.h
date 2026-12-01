#pragma once

#include "GCodeParser.h"

// Parsed once with the immutable source. Reading a marker during lookahead
// never opens or closes a range. Only the committed execution PC can do that.
struct NCExecutionRangeMarker
{
    int code = 0;
    int id = 0;
    const char* error = nullptr;

    bool IsValid() const noexcept { return code != 0 && error == nullptr; }

    static bool ReadUnsigned(const std::string& word, int limit, int& out) noexcept
    {
        std::size_t i = 0;
        if (i < word.size() && word[i] == '+') ++i;
        const std::size_t first = i;
        int value = 0;
        while (i < word.size() && word[i] >= '0' && word[i] <= '9')
        {
            const int digit = word[i++] - '0';
            if (value > (limit - digit) / 10) return false;
            value = value * 10 + digit;
        }
        if (i == first || value > limit) return false;
        if (i < word.size() && word[i] == '.')
        {
            const std::size_t fraction = ++i;
            while (i < word.size() && word[i] == '0') ++i;
            if (i == fraction) return false;
        }
        if (i != word.size()) return false;
        out = value;
        return true;
    }

    static NCExecutionRangeMarker Decode(const NCParsedBlock& source) noexcept
    {
        NCExecutionRangeMarker marker{};
        for (int i = 0; i < source.gCount && i < NC_MAX_G_CODES_PER_BLOCK; ++i)
        {
            int code = 0;
            if (ReadUnsigned(source.gExpressions[i], 183, code) && (code == 182 || code == 183))
            {
                marker.code = code;
                break;
            }
        }
        if (!marker.code) return marker;
        if (source.error != NCParseError::NONE || source.controlType != NCParsedControlType::NONE ||
            source.gCount != 1 || source.mCount != 0 || source.duplicateAddressMask != 0)
            marker.error = "STANDALONE_ROW_REQUIRED";
        else if (!source.has('P')) marker.error = "MISSING_P";
        else if (!ReadUnsigned(source.expression('P'), 9999, marker.id) || marker.id < 1)
            marker.error = "P_LITERAL_INTEGER_1_TO_9999_REQUIRED";
        else
        {
            for (char word = 'A'; word <= 'Z'; ++word)
                if (word != 'P' && word != 'N' && source.has(word)) marker.error = "UNEXPECTED_ADDRESS";
            int sequence = 0;
            if (source.has('N') && !GCodeParser::TryExtractLiteralSequenceNumber(source, sequence))
                marker.error = "LITERAL_SEQUENCE_NUMBER_REQUIRED";
        }
        return marker;
    }
};
