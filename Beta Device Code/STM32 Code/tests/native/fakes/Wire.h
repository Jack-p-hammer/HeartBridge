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
};

struct Smbus {
    std::map<uint8_t, std::map<uint8_t, uint16_t>> words;  // address -> command -> the word it reads
    // address -> what endTransmission() returns for it (Wire's codes: 2 = NACK on address, 5 = timeout). Missing: 0
    std::map<uint8_t, uint8_t> status;
    std::set<uint8_t> short_reads;  // addresses whose requestFrom() comes back a byte short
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

    void begin() {
        begun = true;
    }

    void setClock(uint32_t hz) {
        clock_hz = hz;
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
        const uint8_t status = status_entry != fake::smbus.status.end() ? status_entry->second : 0;
        const uint8_t command = _tx.empty() ? 0 : _tx[0];
        uint16_t value = 0;
        if (_tx.size() >= 3) {
            value = static_cast<uint16_t>(_tx[1] | (_tx[2] << 8));
        }
        fake::smbus.log.push_back({_tx_address, command, _tx.size() >= 3, value, status});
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

    uint8_t requestFrom(uint8_t address, uint8_t quantity) {
        _rx.clear();
        const uint16_t word = fake::smbus.words[address][_read_command];
        _rx.push_back(static_cast<uint8_t>(word & 0xFF));
        _rx.push_back(static_cast<uint8_t>(word >> 8));
        if (address != _read_address || fake::smbus.short_reads.count(address) > 0) {
            _rx.pop_back();
        }
        while (_rx.size() > quantity) {
            _rx.pop_back();
        }
        fake::smbus.log.back().value = word;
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

private:
    uint8_t _tx_address = 0;
    std::vector<uint8_t> _tx;
    uint8_t _read_address = 0;
    uint8_t _read_command = 0;
    std::deque<uint8_t> _rx;
};
