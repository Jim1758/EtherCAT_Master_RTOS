// NC macro operands for the PLC scan image.
#pragma once
#include <cstdint>
#include <cstring>

enum class NCPlcBank : std::uint8_t { I, O, R, DR };

struct NCPlcAddress
{
    NCPlcBank bank = NCPlcBank::I;
    std::uint16_t index = 0U;
};

// Takes normalized NC text. Consume only after validating the entire operand.
inline bool TryParseNCPlcAddress(const char*& cursor, NCPlcAddress& address) noexcept
{
    if (std::strncmp(cursor, "PLC.", 4U) != 0) return false;
    const char* p = cursor + 4U;
    NCPlcBank bank;
    if (*p == 'I') bank = NCPlcBank::I;
    else if (*p == 'O') bank = NCPlcBank::O;
    else if (*p == 'R') bank = NCPlcBank::R;
    else if (p[0] == 'D' && p[1] == 'R')
    {
        bank = NCPlcBank::DR;
        ++p;
    }
    else return false;
    ++p;
    if (*p++ != '[' || *p < '0' || *p > '9') return false;
    unsigned index = 0U;
    do
    {
        index = 10U * index + static_cast<unsigned>(*p++ - '0');
        if (index > 999U) return false;
    } while (*p >= '0' && *p <= '9');
    if (*p++ != ']') return false;
    address.bank = bank;
    address.index = static_cast<std::uint16_t>(index);
    cursor = p;
    return true;
}
