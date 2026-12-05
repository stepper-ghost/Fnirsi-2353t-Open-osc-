#pragma once
#include "bluetooth.hpp"
#include "network.hpp"

namespace openosc::companion {
inline void writeRadioStatus(Frame &reply, Network &network, const Bluetooth &bluetooth, Bridge &bridge,
                             uint8_t requested, SignalLevels levels, uint8_t extraFlags = 0,
                             uint8_t extraDetails = 0) {
    const auto mode = network.mode();
    reply.data[1] = uint8_t(mode);
    reply.data[2] = network.flags() | Flag::WifiSettings | extraFlags | (bluetooth.enabled() ? Flag::Ble : 0);
    reply.data[3] = network.idle();
    reply.data[4] = network.count() | extraDetails;
    if ((requested & IncludeScpiSession) && bridge.session()) reply.data[4] |= ScpiSession;
    put32(reply.data + 5, network.ipv4());
    put32(reply.data + 9, network.passkey());
    if (mode == Mode::AccessPoint)
        std::strncpy(reinterpret_cast<char *>(reply.data + LegacyApPasswordOffset), network.apPassword(),
                     LegacyApPasswordBytes);
    unsigned offset = NetworkNameOffset;
    if (requested & IncludeWifiSettings) {
        reply.data[offset++] = network.wifiPower();
        if (mode == Mode::AccessPoint) {
            const auto size = std::strlen(network.apPassword());
            reply.data[offset++] = size;
            std::memcpy(reply.data + offset, network.apPassword(), size);
            offset += size;
        }
    }
    if (requested & IncludeSignalLevels) writeStatusSignals(reply, offset, levels);
    const char *name = mode == Mode::Station ? network.ssid() : network.name();
    const auto size = std::strlen(name);
    std::memcpy(reply.data + offset, name, size);
    reply.size = offset + size;
}

// Common wireless commands for the ZT USART and FNIRSI SPI transports.
inline bool radioCommand(const Frame &request, Frame &reply, uint32_t now, Network &network,
                         Bluetooth &bluetooth, Bridge &bridge, bool updating) {
    switch (request.command) {
    case Command::Mode:
        if (updating) return false;
        if (request.size == 1 && request.data[0] == uint8_t(Mode::Station) && !*network.ssid()) {
            reply.data[0] = uint8_t(Result::NoSavedNetwork);
            return true;
        }
        return request.size == 1 && network.mode(Mode(request.data[0]), now);
    case Command::Scan:
        return !request.size && network.scan();
    case Command::Network: {
        const auto *ap = request.size == 1 ? network.network(request.data[0]) : nullptr;
        if (!ap) return false;
        const auto bytes = strnlen(reinterpret_cast<const char *>(ap->ssid), SsidBytes);
        reply.data[1] = request.data[0];
        reply.data[2] = ap->authmode != WIFI_AUTH_OPEN;
        reply.data[3] = uint8_t(ap->rssi);
        std::memcpy(reply.data + 4, ap->ssid, bytes);
        reply.size = 4 + bytes;
        return true;
    }
    case Command::Join: {
        const unsigned bytes = request.size ? request.data[0] : 0;
        if (!bytes || bytes > SsidBytes || bytes + 1 > request.size || request.size - bytes - 1 > PasswordBytes ||
            std::memchr(request.data + 1, 0, request.size - 1)) return false;
        char ssid[SsidBytes + 1]{}, password[PasswordBytes + 1]{};
        std::memcpy(ssid, request.data + 1, bytes);
        std::memcpy(password, request.data + 1 + bytes, request.size - bytes - 1);
        return !updating && network.join(ssid, password, now);
    }
    case Command::Bluetooth:
        return request.size == 1 && request.data[0] < 2 &&
               bluetooth.enable(request.data[0], network.name(), network.passkey());
    case Command::Tcp:
        return request.size == 1 && request.data[0] < 2 && network.setTcp(request.data[0]);
    case Command::Idle:
        return request.size == 1 && network.setIdle(request.data[0]);
    case Command::WifiPower:
        return request.size == 1 && network.setWifiPower(request.data[0]);
    case Command::Clock:
        put32(reply.data + 1, Network::utc());
        reply.size = 5;
        return true;
    case Command::Exchange:
        bridge.exchange(request, reply);
        return true;
    default:
        return false;
    }
}
}
