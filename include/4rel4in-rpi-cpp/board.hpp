#include <bitset>
#include <cstdint>
#include <span>

namespace sw4rel4in {

namespace _detail {
class FileDescriptor {
	int file_{-1};

	void close() noexcept;

public:
	FileDescriptor() noexcept = default;
	FileDescriptor(int file) noexcept : file_{file} {}

	FileDescriptor(FileDescriptor &&other) noexcept;
	FileDescriptor &operator=(FileDescriptor &&other) noexcept;
	FileDescriptor(const FileDescriptor &) = delete;

	~FileDescriptor() noexcept;

	int get() const noexcept { return file_; }
};
}

class Board {
	_detail::FileDescriptor file_;

	std::uint8_t readCommandByte(std::uint8_t command) const;
	void readCommandBlock(std::uint8_t command, std::span<std::uint8_t> result) const;
	void writeCommandByte(std::uint8_t command, std::uint8_t value) const;
	void writeCommandBlock(std::uint8_t command, std::span<const std::uint8_t> value) const;

public:
	static constexpr std::uint8_t NumRelays{4}, NumInputs{4};

	Board(const char *i2cFile, std::uint8_t stack);

	std::bitset<NumRelays> getRelays() const;
	void setRelays(std::bitset<NumRelays> values) const;
	void closeRelays(std::bitset<NumRelays> mask) const, openRelays(std::bitset<NumRelays> mask) const;
	void setRelay(std::uint8_t relay, bool closed) {
		const auto mask = std::bitset<NumRelays>{}.set(relay);
		if (closed) closeRelays(mask);
		else openRelays(mask);
	}

	bool getButton() const, getButtonLatch(bool reset = true) const;
	void resetButtonLatch() const;

	std::bitset<NumInputs> getInputsDc() const, getInputsAc() const;

	std::bitset<NumInputs> getPulseCountersEnabled() const;
	void setPulseCountersEnabled(std::bitset<NumInputs> enabled) const;
	void setPulseCounterEnabled(std::uint8_t input, bool enabled = true) const {
		setPulseCountersEnabled(getPulseCountersEnabled().set(input, enabled));
	}
	std::array<std::uint32_t, NumInputs> getPulseCounters() const;
	void resetPulseCounter(std::uint8_t input) const;
	void resetPulseCounters() const;
};

}
