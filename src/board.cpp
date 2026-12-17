#include "board.hpp"

#include <cassert>
#include <algorithm>
#include <concepts>
#include <format>
#include <limits>
#include <stdexcept>
#include <system_error>
#include <utility>

extern "C" {
// Requires libi2c
#include <i2c/smbus.h>
}
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>

using namespace sw4rel4in;

// https://github.com/SequentMicrosystems/4rel4in-rpi

// https://www.kernel.org/doc/html/latest/i2c/smbus-protocol.html

namespace {

template <std::unsigned_integral Ret>
constexpr Ret readLittleEndian(std::span<const std::uint8_t, sizeof(Ret) / sizeof(std::uint8_t)> data) noexcept {
	Ret ret{};
	for (std::size_t idx{}; idx < data.size(); ++idx)
		ret |= static_cast<Ret>(data[idx] << (std::size_t{8} * idx));
	return ret;
}

template<std::unsigned_integral Int, size_t bitCount>
	requires(bitCount <= std::min(std::numeric_limits<Int>::digits, std::numeric_limits<unsigned long long>::digits))
constexpr Int bitsetToInt(std::bitset<bitCount> bitset) noexcept {
	if constexpr (bitCount <= std::numeric_limits<unsigned long>::digits)
		return static_cast<Int>(bitset.to_ulong());
	else
		return static_cast<Int>(bitset.to_ullong());
}

[[noreturn]] void throwErrno(std::string msg) {
	throw std::system_error(errno, std::generic_category(), std::move(msg));
}

constexpr std::uint8_t SlaveOwnAddressBase{0x0e};

constexpr std::uint8_t
	NumEncoders{2};

constexpr std::uint8_t
	ScanFreqBytes{2},
	PulseCountBytes{4},
	EncCountBytes{4},
	PwnInFillBytes{2},
	InFrequencyBytes{2};

enum Address : std::uint8_t {
	I2C_MEM_RELAY_VAL, // Relay values (R/W)
	I2C_MEM_RELAY_SET, // Close relays with mask
	I2C_MEM_RELAY_CLR, // Open relays with mask
	I2C_MEM_DIG_IN, // Read inputs as DC
	I2C_MEM_AC_IN, // Read inputs as AC
	I2C_MEM_LED_VAL,
	I2C_MEM_LED_SET,
	I2C_MEM_LED_CLR,
	I2C_MEM_LED_MODE, // 0: auto, 1: manual
	I2C_MEM_EDGE_ENABLE, // Enable pulse counters
	I2C_MEM_ENC_ENABLE, // Enable encoders(?)
	I2C_MEM_SCAN_FREQ,
	I2C_MEM_PULSE_COUNT_START = I2C_MEM_SCAN_FREQ + ScanFreqBytes, // Pule counters (R/W)
	I2C_MEM_PPS = I2C_MEM_PULSE_COUNT_START + (Board::NumInputs * PulseCountBytes),
	I2C_MEM_ENC_COUNT_START = I2C_MEM_PPS + Board::NumInputs * InFrequencyBytes,
	I2C_MEM_PWM_IN_FILL = I2C_MEM_ENC_COUNT_START + (NumEncoders * EncCountBytes),
	I2C_MEM_IN_FREQENCY = I2C_MEM_PWM_IN_FILL + (Board::NumInputs * PwnInFillBytes),
	I2C_MEM_IN_FREQENCY_END = I2C_MEM_IN_FREQENCY + (Board::NumInputs * InFrequencyBytes) - 1,
	I2C_MEM_PULSE_COUNT_RESET, // Reset one pulse counter // 2 bytes to be one modbus register
	I2C_MEM_ENC_COUNT_RESET = I2C_MEM_PULSE_COUNT_RESET + 2, // 2 bytes to be one modbus register
	I2C_MODBUS_SETINGS_ADD = I2C_MEM_ENC_COUNT_RESET + 2,
	I2C_NBS1,
	I2C_MBS2,
	I2C_MBS3,
	I2C_MODBUS_ID_OFFSET_ADD,
	I2C_MEM_EXTI_ENABLE,
	I2C_MEM_BUTTON, // Button (R/W); bit 0: state, bit 1: latch

	I2C_MEM_REVISION_HW_MAJOR_ADD = 0x78,
	I2C_MEM_REVISION_HW_MINOR_ADD,
	I2C_MEM_REVISION_MAJOR_ADD,
	I2C_MEM_REVISION_MINOR_ADD,

	SLAVE_BUFF_SIZE,
};

} // namespace


_detail::FileDescriptor::FileDescriptor(FileDescriptor &&other) noexcept {
	*this = std::move(other);
}
_detail::FileDescriptor &_detail::FileDescriptor::operator=(FileDescriptor &&other) noexcept {
	close();
	file_ = std::exchange(other.file_, {});
	return *this;
}

_detail::FileDescriptor::~FileDescriptor() noexcept {
	close();
}

void _detail::FileDescriptor::close() noexcept {
	if (file_ != -1) {
		[[maybe_unused]] auto ret = ::close(file_);
		assert(ret == 0 && "Failed to close file");
	}
}


std::uint8_t Board::readCommandByte(std::uint8_t command) const {
	auto ret = ::i2c_smbus_read_byte_data(file_.get(), command);
	if (ret < 0)
		throwErrno(std::format("Failed to read byte for command {}", command));
	return static_cast<std::uint8_t>(ret);
}

void Board::readCommandBlock(std::uint8_t command, std::span<std::uint8_t> result) const {
	// Note: the board only supports I2C block data, not SMB block data (i2c_smbus_read_block_data)
	assert(result.size() < std::numeric_limits<std::uint8_t>::max());
	auto ret = ::i2c_smbus_read_i2c_block_data(file_.get(), command, static_cast<std::uint8_t>(result.size()), result.data());
	if (ret < 0)
		throwErrno(std::format("Failed to read block for command {}", command));
}

void Board::writeCommandByte(std::uint8_t command, std::uint8_t value) const {
	auto ret = ::i2c_smbus_write_byte_data(file_.get(), command, value);
	if (ret < 0)
		throwErrno(std::format("Failed to write byte for command {}", command));
}

void Board::writeCommandBlock(std::uint8_t command, std::span<const std::uint8_t> value) const {
	assert(value.size() < std::numeric_limits<std::uint8_t>::max());
	auto ret = ::i2c_smbus_write_i2c_block_data(file_.get(), command, static_cast<std::uint8_t>(value.size()), value.data());
	if (ret < 0)
		throwErrno(std::format("Failed to write block for command {}", command));
}

Board::Board(const char *i2cFile, std::uint8_t stack) {
	if (stack >= 8)
		throw std::invalid_argument("Invalid board stack level");
	file_ = ::open(i2cFile, O_RDWR);
	if (file_.get() < 0)
		throwErrno(std::format("Failed to open I2C {}", i2cFile));
	if (::ioctl(file_.get(), I2C_SLAVE, SlaveOwnAddressBase + stack) < 0)
		throwErrno(std::format("Failed to select stack level {} of {}", stack, i2cFile));
	if (auto ver = readCommandByte(I2C_MEM_REVISION_HW_MAJOR_ADD); ver != 4)
		throw std::runtime_error(std::format("Incompatible major hardware version {}", ver));
}

std::bitset<Board::NumRelays> Board::getRelays() const {
	return readCommandByte(I2C_MEM_RELAY_VAL);
}
void Board::setRelays(std::bitset<NumRelays> values) const {
	return writeCommandByte(I2C_MEM_RELAY_VAL, bitsetToInt<std::uint8_t>(values));
}
void Board::closeRelays(std::bitset<NumRelays> mask) const {
	return writeCommandByte(I2C_MEM_RELAY_SET, bitsetToInt<std::uint8_t>(mask));
}
void Board::openRelays(std::bitset<NumRelays> mask) const {
	return writeCommandByte(I2C_MEM_RELAY_CLR, bitsetToInt<std::uint8_t>(mask));
}

std::bitset<Board::NumInputs> Board::getInputsDc() const {
	return readCommandByte(I2C_MEM_DIG_IN);
}
std::bitset<Board::NumInputs> Board::getInputsAc() const {
	return readCommandByte(I2C_MEM_AC_IN);
}

bool Board::getButton() const {
	return std::bitset<2>{readCommandByte(I2C_MEM_BUTTON)} [0] ;
}
bool Board::getButtonLatch(bool reset) const {
	bool value = std::bitset<2>{readCommandByte(I2C_MEM_BUTTON)} [1] ;
	if (reset && value) resetButtonLatch();
	return value;
}
void Board::resetButtonLatch() const {
	writeCommandByte(I2C_MEM_BUTTON, 0);
}

std::bitset<Board::NumInputs> Board::getPulseCountersEnabled() const {
	return readCommandByte(I2C_MEM_EDGE_ENABLE);
}
void Board::setPulseCountersEnabled(std::bitset<NumInputs> enabled) const {
	writeCommandByte(I2C_MEM_EDGE_ENABLE, bitsetToInt<std::uint8_t>(enabled));
}

std::array<std::uint32_t, Board::NumInputs> Board::getPulseCounters() const {
	std::array<std::uint8_t, NumInputs *PulseCountBytes> data;
	readCommandBlock(I2C_MEM_PULSE_COUNT_START, data);
	std::array<std::uint32_t, NumInputs> counts;
	auto dataIt = data.cbegin();
	for (auto &count : counts) {
		const auto startIt = dataIt;
		dataIt += PulseCountBytes;
		count = readLittleEndian<std::uint32_t>(std::span<const std::uint8_t, PulseCountBytes>(startIt, dataIt));
	}
	return counts;
}
void Board::resetPulseCounter(std::uint8_t input) const {
	if (input >= 4)
		throw std::invalid_argument("Invalid input index");
	writeCommandByte(I2C_MEM_PULSE_COUNT_RESET, input);
}
void Board::resetPulseCounters() const {
	std::array<std::uint8_t, NumInputs * PulseCountBytes> data{};
	writeCommandBlock(I2C_MEM_PULSE_COUNT_START, data);
}
