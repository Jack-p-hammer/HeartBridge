// status.h
// What a command did, as its reply reports it (see ../../SCREEN_PROTOCOL.md). Every function that runs part of a
// command returns one
#pragma once

enum class Status {
    OK,
    NOFILE,  // the file isn't on the SD card
    DRAW,    // the image won't decode, or drawing failed
    AUDIO,   // the .wav won't play
    BADCMD,  // anything else wrong with the command
};

// The reason after ERR in a reply, e.g. "NOFILE". Empty for OK
inline const char* status_reason(Status status) {
    switch (status) {
        case Status::OK:
            return "";
        case Status::NOFILE:
            return "NOFILE";
        case Status::DRAW:
            return "DRAW";
        case Status::AUDIO:
            return "AUDIO";
        case Status::BADCMD:
            break;
    }
    return "BADCMD";
}
