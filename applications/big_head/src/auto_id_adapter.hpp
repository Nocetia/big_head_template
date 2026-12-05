#pragma once

#include <cstdint>

namespace big_head::auto_id_adapter
{
void init(std::uint32_t write_count) noexcept;
void update(std::uint32_t now_ms, bool actuators_disabled, std::uint32_t write_count) noexcept;
} // namespace big_head::auto_id_adapter
