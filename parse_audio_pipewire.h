#pragma once
#include <stdint.h>
#include "parse_video.h"

//void init_audio_pipewire(uint8_t* buff, uint8_t version);
int pipewire_init(void);
void pipewire_process_audio(uint8_t* buffer, opcodeinfo op);

// NOTE: shutdown not implemented!
