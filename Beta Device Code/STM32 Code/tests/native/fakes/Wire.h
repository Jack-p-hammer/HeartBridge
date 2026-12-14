// Wire.h
// Native test fake of the core's TwoWire (I2C). The devices on it are fake::smbus: 16-bit registers by address and
// command code, read and written as SMBus words (pmm.cpp). The IMUs' own I2C traffic goes through their library,
// faked in LSM6DSV16XSensor.h, so sensing.cpp only starts its bus here. See Arduino.h
#pragma once

#include <Arduino.h>
#include <set>

namespace fake {

// One SMBus transaction
struct SmbusTransaction {
    uint8_t address;
    uint8_t command;
    bool write;       // a Write Word, or a Read Word's command phase
    uint16_t value;   // the word written, or read
    uint8_t status;   // what endTransmission() returned (0 = OK)
    // The bytes on the wire, as the PMM35 Specification's examples (Spec 6) show them: each address byte is the 7-bit
    // address shifted left with the R/W bit (0x66 is 0x33 writing), then the bytes after it. A Read Word is the
    // command phase, then (after its repeated start) the read address byte and the bytes read
    std::vector<uint8_t> wire;
    uint32_t at_ms;  // fake::now_ms when it went out
};

struct Smbus {
    std::map<uint8_t, std::map<uint8_t, uint16_t>> words;  // address -> command -> the word it reads
    // address -> what endTransmission() returns for it. Missing: 0. Only the codes the STM32 core returns: 3 for any
    // NACK (a device that isn't there, too), 4 for a timeout, a busy bus or lost arbitration
    std::map<uint8_t, uint8_t> status;
    // address -> what endTransmission() returns for its next transactions, in order, before status applies again
    std::map<uint8_t, std::vector<uint8_t>> next_statuses;
    // Addresses whose requestFrom() fails: the core's reads come back whole or not at all (0 bytes)
    std::set<uint8_t> failed_reads;
    std::vector<SmbusTransaction> log;  // every transaction, in order
};
inline Smbus smbus;

// The transactions with an address, e.g. to check a register was never touched
inline std::vector<SmbusTransaction> smbus_transactions(uint8_t address) {
    std::vector<SmbusTransaction> found;
    for (const SmbusTransaction& transaction : smbus.log) {
        if (transaction.address == address) {
            found.push_back(transaction);
        }
    }
    return found;
}

}  // namespace fake

class TwoWire {
public:
    TwoWire(uint32_t sda, uint32_t scl) {
        (void)sda;
        (void)scl;
    }

    // Like the STM32 core's: (re)starts the bus at 100 kHz
    void begin() {
        begun = true;
        begin_calls++;
        clock_hz = 100000;
    }

    void setClock(uint32_t hz) {
        clock_hz = hz;
        set_clock_calls++;
    }

    void beginTransmission(uint8_t address) {
        _tx_address = address;
        _tx.clear();
    }

    size_t write(uint8_t data) {
        _tx.push_back(data);
        return 1;
    }

    uint8_t endTransmission(bool send_stop = true) {
        const auto status_entry = fake::smbus.status.find(_tx_address);
        uint8_t status = status_entry != fake::smbus.status.end() ? status_entry->second : 0;
        std::vector<uint8_t>& next_statuses = fake::smbus.next_statuses[_tx_address];
        if (!next_statuses.empty()) {
            status = next_statuses.front();
            next_statuses.erase(next_statuses.begin());
        }
        const uint8_t command = _tx.empty() ? 0 : _tx[0];
        uint16_t value = 0;
        if (_tx.size() >= 3) {
            value = static_cast<uint16_t>(_tx[1] | (_tx[2] << 8));
        }
        std::vector<uint8_t> wire = {static_cast<uint8_t>(_tx_address << 1)};
        wire.insert(wire.end(), _tx.begin(), _tx.end());
        fake::smbus.log.push_back({_tx_address, command, _tx.size() >= 3, value, status, wire, fake::now_ms});
        _read_address = NO_READ;
        if (status != 0) {
            return status;
        }
        if (!send_stop && _tx.size() == 1) {
            _read_address = _tx_address;
            _read_command = command;
        } else if (_tx.size() >= 3) {
            fake::smbus.words[_tx_address][command] = value;
        }
        return 0;
    }

    // Only the second half of a Read Word answers: a read of the address whose command code was just sent without a
    // stop (endTransmission(false)). Anything else reads nothing
    uint8_t requestFrom(uint8_t address, uint8_t quantity) {
        _rx.clear();
        const bool repeated_start = address == _read_address;
        _read_address = NO_READ;
        if (!repeated_start) {
            return 0;
        }
        fake::SmbusTransaction& transaction = fake::smbus.log.back();
        if (fake::smbus.failed_reads.count(address) > 0) {
            transaction.status = 4;
            return 0;
        }
        const uint16_t word = fake::smbus.words[address][_read_command];
        _rx.push_back(static_cast<uint8_t>(word & 0xFF));
        _rx.push_back(static_cast<uint8_t>(word >> 8));
        while (_rx.size() > quantity) {
            _rx.pop_back();
        }
        transaction.value = word;
        transaction.wire.push_back(static_cast<uint8_t>((address << 1) | 1));
        transaction.wire.insert(transaction.wire.end(), _rx.begin(), _rx.end());
        return static_cast<uint8_t>(_rx.size());
    }

    int available() {
        return static_cast<int>(_rx.size());
    }

    int read() {
        if (_rx.empty()) {
            return -1;
        }
        const uint8_t data = _rx.front();
        _rx.pop_front();
        return data;
    }

    bool begun = false;
    uint32_t clock_hz = 0;
    int begin_calls = 0;
    int set_clock_calls = 0;

private:
    static constexpr uint8_t NO_READ = 0xFF;  // not a 7-bit address
    uint8_t _tx_address = 0;
    std::vector<uint8_t> _tx;
    uint8_t _read_address = NO_READ;
    uint8_t _read_command = 0;
    std::deque<uint8_t> _rx;
};
