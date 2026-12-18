// test_02_audio
// Tier 0 (the module on the fake hardware): audio.cpp, the looped .wav prompts, on the fake I2S channel and ES8311
// codec, with its prompts on the fake SD card. The fake I2S plays its DMA buffer as the hardware does, so a test hears
// (fake::i2s.played) exactly what the speaker would: each prompt sample for sample, the silence between plays, and any
// gap where the main loop didn't refill the buffer in time. Covers the AUD and AUDSTOP commands' audio, and that every
// prompt in src/audio/ plays
#include <unity.h>  // first, so PlatformIO finds Unity for this test

#include "with_audio.h"
#include "with_fake_board.h"

namespace {

void init_audio() {
    TEST_ASSERT_STATUS(Status::OK, audio::init());
}

// Play a prompt made from wav, returning the index in fake::i2s.played where it starts
size_t play(const Wav& wav, uint32_t repeat_ms, const char* file = "prompt.wav") {
    sd_write_wav(file, wav);
    uint32_t length_ms = 0;
    TEST_ASSERT_STATUS(Status::OK, audio::play(file, repeat_ms, &length_ms));
    fake::i2s.underrun_bytes = 0;
    return fake::i2s.played.size();
}

// plays copies of one play, back to back
std::vector<uint8_t> repeated(const std::vector<uint8_t>& one, int plays) {
    std::vector<uint8_t> bytes;
    for (int i = 0; i < plays; i++) {
        bytes.insert(bytes.end(), one.begin(), one.end());
    }
    return bytes;
}

bool all_silent(const std::vector<uint8_t>& bytes) {
    return std::all_of(bytes.begin(), bytes.end(), [](uint8_t byte) { return byte == 0; });
}

// The prompt's play length a file gets: from AUD's reply value
uint32_t length_of(const Wav& wav) {
    sd_write_wav("length.wav", wav);
    uint32_t length_ms = 0;
    TEST_ASSERT_STATUS(Status::OK, audio::play("length.wav", 0, &length_ms));
    return length_ms;
}

}  // namespace

void setUp() {
    reset_audio();  // first: it closes the prompt it has open, so the card's folder can be emptied
    reset_fakes();
}

void tearDown() {
    reset_audio();
}

// --- init ---

void test_before_init_play_is_audio_and_the_rest_do_nothing() {
    sd_write_wav("prompt.wav", Wav());
    uint32_t length_ms = 0;
    TEST_ASSERT_STATUS(Status::AUDIO, audio::play("prompt.wav", 0, &length_ms));
    audio::update();
    audio::stop();
    TEST_ASSERT_FALSE(fake::i2s.created);
    TEST_ASSERT_EQUAL(0, fake::sd.open_files);
}

void test_init_sets_up_i2s_for_the_codec_with_a_371_ms_buffer() {
    init_audio();
    TEST_ASSERT_EQUAL(I2S_ROLE_MASTER, fake::i2s.chan.role);
    TEST_ASSERT_EQUAL(8, fake::i2s.chan.dma_desc_num);
    TEST_ASSERT_EQUAL(1023, fake::i2s.chan.dma_frame_num);
    TEST_ASSERT_TRUE(fake::i2s.chan.auto_clear);  // silence, not old samples, if the loop ever falls behind
    TEST_ASSERT_EQUAL(22050, fake::i2s.std.clk_cfg.sample_rate_hz);
    TEST_ASSERT_EQUAL(I2S_DATA_BIT_WIDTH_16BIT, fake::i2s.std.slot_cfg.data_bit_width);
    TEST_ASSERT_EQUAL(I2S_SLOT_MODE_MONO, fake::i2s.std.slot_cfg.slot_mode);
    TEST_ASSERT_TRUE(fake::i2s.std.slot_cfg.philips);
    // Pins from board.h, no inversion, no input
    TEST_ASSERT_EQUAL(GPIO_NUM_13, fake::i2s.std.gpio_cfg.mclk);
    TEST_ASSERT_EQUAL(GPIO_NUM_12, fake::i2s.std.gpio_cfg.bclk);
    TEST_ASSERT_EQUAL(GPIO_NUM_10, fake::i2s.std.gpio_cfg.ws);
    TEST_ASSERT_EQUAL(GPIO_NUM_9, fake::i2s.std.gpio_cfg.dout);
    TEST_ASSERT_EQUAL(GPIO_NUM_NC, fake::i2s.std.gpio_cfg.din);
    TEST_ASSERT_EQUAL(0, fake::i2s.std.gpio_cfg.invert_flags.mclk_inv | fake::i2s.std.gpio_cfg.invert_flags.bclk_inv |
                             fake::i2s.std.gpio_cfg.invert_flags.ws_inv);
    // 8 x 1023 mono frames at 22.05 kHz: 371 ms, what audio.cpp's comment says update() has to refill within
    TEST_ASSERT_EQUAL(371, fake::i2s_capacity() / 2 * 1000 / 22050);
}

void test_init_starts_i2s_running_with_a_full_buffer_of_silence() {
    init_audio();
    TEST_ASSERT_TRUE(fake::i2s.enabled);
    TEST_ASSERT_EQUAL(fake::i2s_capacity(), fake::i2s.pending);
    fake::i2s_play_ms(300);
    TEST_ASSERT_TRUE(all_silent(fake::i2s.played));
    TEST_ASSERT_EQUAL(0, fake::i2s.underrun_bytes);
}

void test_init_sets_up_the_es8311_and_its_amplifier_at_full_volume() {
    init_audio();
    TEST_ASSERT_TRUE(fake::codec.have_i2c_cfg);
    TEST_ASSERT_EQUAL(I2C_NUM_1, fake::codec.i2c_cfg.port);
    TEST_ASSERT_EQUAL_HEX8(0x30, fake::codec.i2c_cfg.addr);
    TEST_ASSERT_EQUAL_PTR(&fake::i2c.bus, fake::codec.i2c_cfg.bus_handle);
    TEST_ASSERT_EQUAL(ESP_CODEC_DEV_WORK_MODE_DAC, fake::codec.cfg.codec_mode);
    TEST_ASSERT_EQUAL(GPIO_NUM_53, fake::codec.cfg.pa_pin);  // the NS4150B's enable, active high
    TEST_ASSERT_FALSE(fake::codec.cfg.pa_reverted);
    TEST_ASSERT_FALSE(fake::codec.cfg.master_mode);  // the I2S clocks come from the P4
    TEST_ASSERT_TRUE(fake::codec.cfg.use_mclk);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, fake::codec.cfg.hw_gain.pa_voltage);
    TEST_ASSERT_EQUAL_FLOAT(3.3f, fake::codec.cfg.hw_gain.codec_dac_voltage);
    TEST_ASSERT_EQUAL(1, fake::codec.formats.size());
    TEST_ASSERT_EQUAL(22050, fake::codec.formats[0].sample_rate);
    TEST_ASSERT_EQUAL(16, fake::codec.formats[0].bits_per_sample);
    TEST_ASSERT_EQUAL(1, fake::codec.formats[0].channel);
    TEST_ASSERT_TRUE(fake::codec.enabled);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, fake::codec.volume_db);
    TEST_ASSERT_EQUAL(1, count_logs('I', "Audio ready"));
}

void test_any_part_failing_to_start_is_audio_and_every_prompt_then_fails() {
    const struct {
        const char* what;
        void (*fail)();
        const char* log;
    } failures[] = {
        {"I2S channel", [] { fake::i2s.new_channel_error = ESP_ERR_NOT_FOUND; }, "I2S failed to start"},
        {"I2S mode", [] { fake::i2s.init_std_error = ESP_ERR_INVALID_ARG; }, "I2S failed to start"},
        {"I2S start", [] { fake::i2s.enable_error = ESP_FAIL; }, "I2S failed to start: the codec has no clock"},
        {"I2C", [] { fake::board.i2c_error = ESP_FAIL; }, "I2C failed to start: ESP_FAIL"},
        {"codec control", [] { fake::codec.ctrl_fails = true; }, "ES8311 codec failed to start"},
        {"codec GPIO", [] { fake::codec.gpio_fails = true; }, "ES8311 codec failed to start"},
        {"codec", [] { fake::codec.new_fails = true; }, "ES8311 codec failed to start"},
        {"codec format", [] { fake::codec.set_fs_result = ESP_CODEC_DEV_DRV_ERR; }, "ES8311 codec failed to start"},
        {"codec enable", [] { fake::codec.enable_result = ESP_CODEC_DEV_DRV_ERR; }, "ES8311 codec failed to start"},
        {"codec volume", [] { fake::codec.set_vol_result = ESP_CODEC_DEV_DRV_ERR; }, "ES8311 codec failed to start"},
    };
    for (const auto& failure : failures) {
        setUp();
        failure.fail();
        TEST_ASSERT_STATUS(Status::AUDIO, audio::init());
        TEST_ASSERT_EQUAL_MESSAGE(1, count_logs('E', failure.log), failure.what);
        sd_write_wav("prompt.wav", Wav());
        uint32_t length_ms = 0;
        TEST_ASSERT_STATUS(Status::AUDIO, audio::play("prompt.wav", 0, &length_ms));
        TEST_ASSERT_EQUAL(0, fake::sd.open_files);
    }
}

// --- AUD ---

void test_play_opens_audio_file_and_gives_one_plays_length_in_ms() {
    init_audio();
    Wav wav;
    wav.frames = 800;  // 100 ms at 8 kHz
    sd_write_wav("beep.wav", wav);
    uint32_t length_ms = 0;
    TEST_ASSERT_STATUS(Status::OK, audio::play("beep.wav", 1000, &length_ms));
    TEST_ASSERT_EQUAL(100, length_ms);
    TEST_ASSERT_EQUAL_STRING("/sdcard/audio/beep.wav", fake::sd.opened.back().c_str());
    TEST_ASSERT_EQUAL(1, fake::sd.open_files);  // kept open to loop it
    // Whole milliseconds, rounded down
    wav.frames = 8007;
    TEST_ASSERT_EQUAL(1000, length_of(wav));
    wav.rate = 24000;
    wav.frames = 164160;
    TEST_ASSERT_EQUAL(6840, length_of(wav));
}

void test_the_prompt_starts_at_once_and_loops_with_its_silence_between_plays() {
    init_audio();
    Wav wav;
    wav.frames = 800;  // 100 ms
    const size_t start = play(wav, 50);
    run_audio_ms(3 * 150 + 10);
    TEST_ASSERT_TRUE(starts_with(played_from(start), repeated(one_play(wav, 50), 3)));
    TEST_ASSERT_EQUAL(0, fake::i2s.underrun_bytes);
}

void test_repeat_0_plays_it_back_to_back() {
    init_audio();
    Wav wav;
    wav.frames = 333;  // not a whole number of chunks
    const size_t start = play(wav, 0);
    run_audio_ms(500);
    TEST_ASSERT_TRUE(starts_with(played_from(start), repeated(wav_samples(wav), 10)));
}

void test_a_long_silence_between_plays_is_counted_in_samples() {
    init_audio();
    Wav wav;
    wav.frames = 80;  // 10 ms
    const size_t start = play(wav, 2000);
    run_audio_ms(4100);
    TEST_ASSERT_TRUE(starts_with(played_from(start), repeated(one_play(wav, 2000), 2)));
    // The longest repeat AUD takes, at the highest rate in stereo, still fits the count
    Wav loud;
    loud.rate = 48000;
    loud.channels = 2;
    sd_write_wav("loud.wav", loud);
    uint32_t length_ms = 0;
    TEST_ASSERT_STATUS(Status::OK, audio::play("loud.wav", audio::MAX_REPEAT_MS, &length_ms));
    TEST_ASSERT_EQUAL_UINT32(600000u * 48 * 4, audio::_silence_bytes);
}

void test_stereo_and_other_rates_set_i2s_and_the_codec_only_when_they_change() {
    init_audio();
    Wav stereo;
    stereo.rate = 16000;
    stereo.channels = 2;
    stereo.frames = 1600;
    const size_t start = play(stereo, 0, "stereo.wav");
    TEST_ASSERT_EQUAL(16000, fake::i2s.std.clk_cfg.sample_rate_hz);
    TEST_ASSERT_EQUAL(I2S_SLOT_MODE_STEREO, fake::i2s.std.slot_cfg.slot_mode);
    TEST_ASSERT_EQUAL(16000, fake::codec.formats.back().sample_rate);
    TEST_ASSERT_EQUAL(2, fake::codec.formats.back().channel);
    run_audio_ms(250);
    TEST_ASSERT_TRUE(starts_with(played_from(start), repeated(wav_samples(stereo), 2)));

    const int clock_changes = fake::i2s.clock_changes;
    const size_t formats = fake::codec.formats.size();
    play(stereo, 0, "stereo.wav");
    TEST_ASSERT_EQUAL(clock_changes, fake::i2s.clock_changes);
    TEST_ASSERT_EQUAL(formats, fake::codec.formats.size());

    Wav mono;
    mono.rate = 44100;
    mono.frames = 4410;
    const size_t mono_start = play(mono, 0, "mono.wav");
    TEST_ASSERT_EQUAL(44100, fake::i2s.std.clk_cfg.sample_rate_hz);
    TEST_ASSERT_EQUAL(I2S_SLOT_MODE_MONO, fake::i2s.std.slot_cfg.slot_mode);
    TEST_ASSERT_EQUAL(44100, fake::codec.formats.back().sample_rate);
    run_audio_ms(150);
    TEST_ASSERT_TRUE(starts_with(played_from(mono_start), wav_samples(mono)));
}

void test_a_new_prompt_cuts_in_at_once_with_none_of_the_last_left() {
    init_audio();
    Wav first;
    first.frames = 80000;  // 10 s
    play(first, 0, "first.wav");
    run_audio_ms(120);  // the buffer still holds much of the first, queued
    Wav second;
    second.frames = 400;
    second.channels = 1;
    std::vector<uint8_t> second_file = wav_bytes(second);
    for (size_t i = 44; i < second_file.size(); i += 2) {
        second_file[i] = 0x7F;  // a sample value the first prompt never has
        second_file[i + 1] = 0x7F;
    }
    sd_write("audio/second.wav", second_file);
    uint32_t length_ms = 0;
    TEST_ASSERT_STATUS(Status::OK, audio::play("second.wav", 0, &length_ms));
    const size_t start = fake::i2s.played.size();
    run_audio_ms(1000);
    const std::vector<uint8_t> after = played_from(start);
    TEST_ASSERT_TRUE(std::all_of(after.begin(), after.end(), [](uint8_t byte) { return byte == 0x7F; }));
    TEST_ASSERT_EQUAL(1, fake::sd.open_files);
}

void test_playing_the_same_prompt_again_starts_it_over() {
    init_audio();
    Wav wav;
    wav.frames = 8000;  // 1 s
    play(wav, 0);
    run_audio_ms(300);
    const size_t start = play(wav, 0);
    run_audio_ms(1100);
    TEST_ASSERT_TRUE(starts_with(played_from(start), wav_samples(wav)));
}

void test_a_missing_prompt_is_nofile_and_leaves_silence() {
    init_audio();
    play(Wav(), 0);
    run_audio_ms(30);
    uint32_t length_ms = 0;
    TEST_ASSERT_STATUS(Status::NOFILE, audio::play("missing.wav", 0, &length_ms));
    const size_t start = fake::i2s.played.size();
    run_audio_ms(500);
    TEST_ASSERT_TRUE(all_silent(played_from(start)));
    TEST_ASSERT_EQUAL(0, fake::sd.open_files);
    TEST_ASSERT_TRUE(fake::i2s.enabled);  // the codec keeps its clocks
    // And without a card
    sd_write_wav("prompt.wav", Wav());
    fake::sd.mounted = false;
    TEST_ASSERT_STATUS(Status::NOFILE, audio::play("prompt.wav", 0, &length_ms));
}

// --- .wav files ---

void test_wav_files_in_every_form_the_prompts_can_take_play() {
    const struct {
        const char* what;
        void (*make)(Wav&);
    } forms[] = {
        {"plain", [](Wav&) {}},
        {"a LIST chunk first, odd-sized", [](Wav& wav) { wav.list_chunk = true; }},
        {"an 18-byte fmt", [](Wav& wav) { wav.fmt_size = 18; }},
        {"extensible", [](Wav& wav) { wav.format = 0xFFFE; wav.fmt_size = 40; }},
        {"8 kHz", [](Wav& wav) { wav.rate = 8000; }},
        {"48 kHz stereo", [](Wav& wav) { wav.rate = 48000; wav.channels = 2; wav.frames = 4800; }},
    };
    for (const auto& form : forms) {
        setUp();
        init_audio();
        Wav wav;
        form.make(wav);
        const size_t start = play(wav, 0);
        run_audio_ms(1000.0 * wav.frames / wav.rate + 20);
        TEST_ASSERT_TRUE_MESSAGE(starts_with(played_from(start), wav_samples(wav)), form.what);
    }
}

void test_a_data_size_past_the_files_end_or_a_part_frame_plays_only_whole_frames_there() {
    init_audio();
    Wav wav;
    wav.frames = 800;
    wav.data_size = 1000000;  // the header says more than the file has
    TEST_ASSERT_EQUAL(100, length_of(wav));
    const size_t start = play(wav, 0);
    run_audio_ms(250);
    TEST_ASSERT_TRUE(starts_with(played_from(start), repeated(wav_samples(wav), 2)));

    Wav odd;
    odd.channels = 2;
    odd.frames = 800;
    odd.extra_data_bytes = 3;  // and the data chunk's size says so
    const size_t odd_start = play(odd, 0);
    run_audio_ms(250);
    TEST_ASSERT_TRUE(starts_with(played_from(odd_start), repeated(wav_samples(odd), 2)));
}

void test_chunks_after_the_samples_arent_played() {
    // Audacity writes LIST and id3 chunks after the samples (the prompts have them): a play is the samples alone
    init_audio();
    Wav wav;
    wav.tags_after_data = true;
    TEST_ASSERT_EQUAL(100, length_of(wav));
    const size_t start = play(wav, 0);
    run_audio_ms(250);
    TEST_ASSERT_TRUE(starts_with(played_from(start), repeated(wav_samples(wav), 2)));
}

void test_wav_files_the_codec_cant_play_are_audio_and_leave_silence() {
    const struct {
        const char* what;
        void (*make)(Wav&);
        const char* log;
    } forms[] = {
        {"8-bit", [](Wav& wav) { wav.bits = 8; }, "Unsupported .wav"},
        {"24-bit", [](Wav& wav) { wav.bits = 24; }, "Unsupported .wav"},
        {"float", [](Wav& wav) { wav.format = 3; }, "Unsupported .wav"},
        {"no channels", [](Wav& wav) { wav.channels = 0; }, "Unsupported .wav"},
        {"3 channels", [](Wav& wav) { wav.channels = 3; }, "Unsupported .wav"},
        {"7999 Hz", [](Wav& wav) { wav.rate = 7999; }, "Unsupported .wav"},
        {"48001 Hz", [](Wav& wav) { wav.rate = 48001; }, "Unsupported .wav"},
        {"data before fmt", [](Wav& wav) { wav.data_before_fmt = true; }, "No format before the samples"},
        {"no data chunk", [](Wav& wav) { wav.no_data = true; }, "No samples in the .wav"},
        {"no samples", [](Wav& wav) { wav.frames = 0; }, "No samples in the .wav"},
        {"less than a frame", [](Wav& wav) { wav.channels = 2; wav.frames = 0; wav.extra_data_bytes = 3; },
         "No samples in the .wav"},
    };
    for (const auto& form : forms) {
        setUp();
        init_audio();
        play(Wav(), 0, "before.wav");
        run_audio_ms(30);
        Wav wav;
        form.make(wav);
        sd_write_wav("bad.wav", wav);
        uint32_t length_ms = 0;
        TEST_ASSERT_STATUS(Status::AUDIO, audio::play("bad.wav", 0, &length_ms));
        TEST_ASSERT_EQUAL_MESSAGE(1, count_logs('E', form.log), form.what);
        const size_t start = fake::i2s.played.size();
        run_audio_ms(400);
        TEST_ASSERT_TRUE_MESSAGE(all_silent(played_from(start)), form.what);
        TEST_ASSERT_EQUAL_MESSAGE(0, fake::sd.open_files, form.what);
    }
}

void test_files_that_arent_wav_are_audio() {
    init_audio();
    uint32_t length_ms = 0;
    sd_write("audio/text.wav", {'n', 'o', 't', ' ', 'a', ' ', 'w', 'a', 'v', 'e', ' ', 'f', 'i', 'l', 'e'});
    TEST_ASSERT_STATUS(Status::AUDIO, audio::play("text.wav", 0, &length_ms));
    std::vector<uint8_t> avi = wav_bytes(Wav());
    avi[8] = 'A';  // RIFF, but AVI rather than WAVE
    sd_write("audio/avi.wav", avi);
    TEST_ASSERT_STATUS(Status::AUDIO, audio::play("avi.wav", 0, &length_ms));
    sd_write("audio/short.wav", {'R', 'I', 'F', 'F'});
    TEST_ASSERT_STATUS(Status::AUDIO, audio::play("short.wav", 0, &length_ms));
    TEST_ASSERT_EQUAL(3, count_logs('E', "Not a .wav file"));
    TEST_ASSERT_EQUAL(0, fake::sd.open_files);
}

// A plain .wav with junk_chunks 2-byte JUNK chunks between its RIFF header and its "fmt "
std::vector<uint8_t> wav_after_junk(int junk_chunks) {
    std::vector<uint8_t> bytes = wav_bytes(Wav());
    std::vector<uint8_t> junk;
    for (int i = 0; i < junk_chunks; i++) {
        put_tag(junk, "JUNK");
        put_le32(junk, 2);
        junk.push_back(0);
        junk.push_back(0);
    }
    bytes.insert(bytes.begin() + 12, junk.begin(), junk.end());
    return bytes;
}

void test_a_wav_is_read_up_to_its_16th_chunk_for_its_samples() {
    init_audio();
    uint32_t length_ms = 0;
    sd_write("audio/fourteen.wav", wav_after_junk(14));  // "fmt " and "data" are its 15th and 16th
    TEST_ASSERT_STATUS(Status::OK, audio::play("fourteen.wav", 0, &length_ms));
    TEST_ASSERT_EQUAL(100, length_ms);
    sd_write("audio/fifteen.wav", wav_after_junk(15));
    TEST_ASSERT_STATUS(Status::AUDIO, audio::play("fifteen.wav", 0, &length_ms));
    TEST_ASSERT_EQUAL(1, count_logs('E', "No samples in the .wav's first 16 chunks"));
    TEST_ASSERT_EQUAL(0, fake::sd.open_files);
}

void test_a_chunk_size_fseek_cant_skip_is_audio() {
    // fseek()'s offset is a 32-bit long on the ESP32-P4: a size (plus its pad byte) past INT32_MAX would wrap round
    // to a seek backwards, and the chunks would be read over and over
    const uint32_t corrupt_sizes[] = {0x7FFFFFFFu, 0x80000000u, 0xFFFFFFFEu, 0xFFFFFFFFu};
    for (const uint32_t size : corrupt_sizes) {
        setUp();
        init_audio();
        std::vector<uint8_t> bytes = wav_after_junk(1);
        bytes[16] = static_cast<uint8_t>(size);
        bytes[17] = static_cast<uint8_t>(size >> 8);
        bytes[18] = static_cast<uint8_t>(size >> 16);
        bytes[19] = static_cast<uint8_t>(size >> 24);
        sd_write("audio/corrupt.wav", bytes);
        uint32_t length_ms = 0;
        TEST_ASSERT_STATUS(Status::AUDIO, audio::play("corrupt.wav", 0, &length_ms));
        TEST_ASSERT_EQUAL(1, count_logs('E', "Corrupt .wav"));
        TEST_ASSERT_EQUAL(0, fake::sd.open_files);
    }
    // The biggest it can skip is skipped (past the file's end, so it has no samples)
    setUp();
    init_audio();
    std::vector<uint8_t> bytes = wav_after_junk(1);
    bytes[16] = 0xFE;
    bytes[17] = 0xFF;
    bytes[18] = 0xFF;
    bytes[19] = 0x7F;
    sd_write("audio/huge.wav", bytes);
    uint32_t length_ms = 0;
    TEST_ASSERT_STATUS(Status::AUDIO, audio::play("huge.wav", 0, &length_ms));
    TEST_ASSERT_EQUAL(0, count_logs('E', "Corrupt .wav"));
    TEST_ASSERT_EQUAL(0, fake::sd.open_files);
}

// --- Failures while playing ---

void test_a_rate_the_codec_or_i2s_refuses_is_audio_and_is_set_again_next_time() {
    init_audio();
    Wav wav;
    wav.rate = 16000;
    sd_write_wav("prompt.wav", wav);
    uint32_t length_ms = 0;
    fake::codec.set_fs_result = ESP_CODEC_DEV_DRV_ERR;
    TEST_ASSERT_STATUS(Status::AUDIO, audio::play("prompt.wav", 0, &length_ms));
    TEST_ASSERT_EQUAL(1, count_logs('E', "Can't set the audio to 16000 Hz, 1 channels"));
    fake::codec.set_fs_result = ESP_CODEC_DEV_OK;
    TEST_ASSERT_STATUS(Status::OK, audio::play("prompt.wav", 0, &length_ms));
    TEST_ASSERT_EQUAL(16000, fake::codec.formats.back().sample_rate);

    // Back at the prompts' 22.05 kHz, but the I2S clock won't change
    fake::i2s.reconfig_clock_error = ESP_ERR_INVALID_ARG;
    Wav prompt;
    prompt.rate = 22050;
    sd_write_wav("other.wav", prompt);
    TEST_ASSERT_STATUS(Status::AUDIO, audio::play("other.wav", 0, &length_ms));
    TEST_ASSERT_EQUAL(0, fake::sd.open_files);
    fake::i2s.reconfig_clock_error = ESP_OK;
    TEST_ASSERT_STATUS(Status::OK, audio::play("other.wav", 0, &length_ms));
    TEST_ASSERT_EQUAL(22050, fake::i2s.std.clk_cfg.sample_rate_hz);
}

void test_i2s_not_starting_is_audio() {
    init_audio();
    sd_write_wav("prompt.wav", Wav());
    fake::i2s.enable_error = ESP_FAIL;
    uint32_t length_ms = 0;
    TEST_ASSERT_STATUS(Status::AUDIO, audio::play("prompt.wav", 0, &length_ms));
    TEST_ASSERT_EQUAL(0, fake::sd.open_files);
    fake::i2s.enable_error = ESP_OK;
    TEST_ASSERT_STATUS(Status::OK, audio::play("prompt.wav", 0, &length_ms));
}

void test_a_read_failing_while_starting_is_audio_and_leaves_silence() {
    init_audio();
    sd_write_wav("prompt.wav", Wav());
    fake::sd.reads_left = 44;  // the header reads, the samples don't
    uint32_t length_ms = 0;
    TEST_ASSERT_STATUS(Status::AUDIO, audio::play("prompt.wav", 0, &length_ms));
    TEST_ASSERT_EQUAL(1, count_logs('E', "/sdcard/audio/prompt.wav: read failed"));
    TEST_ASSERT_EQUAL(0, fake::sd.open_files);
    const size_t start = fake::i2s.played.size();
    run_audio_ms(400);
    TEST_ASSERT_TRUE(all_silent(played_from(start)));
}

void test_a_read_failing_while_playing_stops_the_prompt_for_silence() {
    init_audio();
    Wav wav;
    wav.frames = 80000;  // 10 s at 8 kHz, more than the buffer
    sd_write_wav("prompt.wav", wav);
    fake::sd.reads_left = 44 + 40000;  // fails 2.5 s in
    uint32_t length_ms = 0;
    TEST_ASSERT_STATUS(Status::OK, audio::play("prompt.wav", 0, &length_ms));
    const size_t start = fake::i2s.played.size();
    run_audio_ms(4000);
    TEST_ASSERT_EQUAL(1, count_logs('E', "Reading the prompt failed, stopped it"));
    TEST_ASSERT_FALSE(audio::_playing);
    TEST_ASSERT_EQUAL(0, fake::sd.open_files);
    const std::vector<uint8_t> after = played_from(start);
    const std::vector<uint8_t> samples = wav_samples(wav);
    // What had played before the read failed (the 1 s of it still queued in the buffer is cut, as AUDSTOP cuts it)
    TEST_ASSERT_TRUE(starts_with(after, std::vector<uint8_t>(samples.begin(), samples.begin() + 40000 - 16368)));
    TEST_ASSERT_TRUE(all_silent(std::vector<uint8_t>(after.end() - 8000, after.end())));
}

void test_an_i2s_write_failing_while_playing_stops_the_prompt() {
    init_audio();
    Wav wav;
    wav.frames = 80000;  // 10 s at 8 kHz, more than the buffer
    sd_write_wav("prompt.wav", wav);
    uint32_t length_ms = 0;
    TEST_ASSERT_STATUS(Status::OK, audio::play("prompt.wav", 0, &length_ms));
    run_audio_ms(1000);
    fake::i2s.write_error = ESP_ERR_INVALID_STATE;
    run_audio_ms(1000);
    TEST_ASSERT_EQUAL(1, count_logs('E', "I2S write failed: ESP_ERR_INVALID_STATE, stopped the prompt"));
    TEST_ASSERT_FALSE(audio::_playing);
    TEST_ASSERT_EQUAL(0, fake::sd.open_files);
}

void test_a_file_name_too_long_for_the_path_is_nofile() {
    init_audio();
    const std::string name(100, 'a');
    uint32_t length_ms = 0;
    TEST_ASSERT_STATUS(Status::NOFILE, audio::play(name.c_str(), 0, &length_ms));
    TEST_ASSERT_EQUAL(1, count_logs('E', "File name too long"));
    TEST_ASSERT_EQUAL(0, fake::sd.open_files);
}

// --- AUDSTOP ---

void test_stop_plays_silence_at_once_and_closes_the_prompt() {
    init_audio();
    Wav wav;
    wav.frames = 80000;
    play(wav, 0);
    run_audio_ms(100);  // the buffer still holds much of it, queued
    audio::stop();
    TEST_ASSERT_EQUAL(0, fake::sd.open_files);
    TEST_ASSERT_TRUE(fake::i2s.enabled);
    const size_t start = fake::i2s.played.size();
    run_audio_ms(1000);
    TEST_ASSERT_TRUE(all_silent(played_from(start)));  // none of the prompt left in the buffer plays
}

void test_stop_with_nothing_playing_does_nothing() {
    init_audio();
    const size_t pending = fake::i2s.pending;
    audio::stop();
    TEST_ASSERT_TRUE(fake::i2s.enabled);
    TEST_ASSERT_EQUAL(pending, fake::i2s.pending);
    play(Wav(), 0);
    audio::stop();
    audio::stop();
    TEST_ASSERT_TRUE(fake::i2s.enabled);
}

// --- Keeping up ---

void test_refilling_within_the_buffers_time_never_lets_it_run_dry() {
    const struct {
        uint32_t rate;
        double update_ms;
    } cases[] = {{22050, 1}, {22050, 330}, {44100, 1}, {44100, 150}};
    for (const auto& c : cases) {
        setUp();
        init_audio();
        Wav wav;
        wav.rate = c.rate;
        wav.frames = c.rate * 3;  // 3 s
        play(wav, 500);
        run_audio_ms(5000, c.update_ms);
        TEST_ASSERT_EQUAL(0, fake::i2s.underrun_bytes);
    }
}

void test_refilling_slower_than_the_buffers_time_lets_it_run_dry() {
    // 44.1 kHz holds 186 ms: a loop slower than that leaves gaps, so commands must stay well under it
    init_audio();
    Wav wav;
    wav.rate = 44100;
    wav.frames = 44100 * 3;
    play(wav, 0);
    TEST_ASSERT_INT_WITHIN(1, 186, fake::i2s_capacity() / 2 * 1000 / 44100);
    run_audio_ms(3000, 250);
    TEST_ASSERT_TRUE(fake::i2s.underrun_bytes > 0);
}

// --- The real prompts ---

void test_every_prompt_on_the_sd_card_plays_and_gives_its_length() {
    init_audio();
    fake::sd.root = REAL_SD_ROOT;
    int prompts = 0;
    for (const auto& entry : std::filesystem::directory_iterator(std::string(REAL_SD_ROOT) + "/audio")) {
        const std::string name = entry.path().filename().string();
        uint32_t length_ms = 0;
        TEST_ASSERT_STATUS(Status::OK, audio::play(name.c_str(), 1000, &length_ms));
        TEST_ASSERT_TRUE_MESSAGE(length_ms > 300, name.c_str());
        // As the README says: 22.05 kHz mono
        TEST_ASSERT_EQUAL_MESSAGE(22050, audio::_sample_rate, name.c_str());
        TEST_ASSERT_EQUAL_MESSAGE(1, audio::_channels, name.c_str());
        run_audio_ms(50);
        prompts++;
    }
    TEST_ASSERT_EQUAL(9, prompts);  // the nine the MCU plays
    // alignment.wav is 84812 frames at 22.05 kHz (Python's wave module agrees), 3846.4 ms. SCREEN_PROTOCOL.md's example
    // reply, OK,6840, is only an example
    uint32_t length_ms = 0;
    TEST_ASSERT_STATUS(Status::OK, audio::play("alignment.wav", 1000, &length_ms));
    TEST_ASSERT_EQUAL(3846, length_ms);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_before_init_play_is_audio_and_the_rest_do_nothing);
    RUN_TEST(test_init_sets_up_i2s_for_the_codec_with_a_371_ms_buffer);
    RUN_TEST(test_init_starts_i2s_running_with_a_full_buffer_of_silence);
    RUN_TEST(test_init_sets_up_the_es8311_and_its_amplifier_at_full_volume);
    RUN_TEST(test_any_part_failing_to_start_is_audio_and_every_prompt_then_fails);
    RUN_TEST(test_play_opens_audio_file_and_gives_one_plays_length_in_ms);
    RUN_TEST(test_the_prompt_starts_at_once_and_loops_with_its_silence_between_plays);
    RUN_TEST(test_repeat_0_plays_it_back_to_back);
    RUN_TEST(test_a_long_silence_between_plays_is_counted_in_samples);
    RUN_TEST(test_stereo_and_other_rates_set_i2s_and_the_codec_only_when_they_change);
    RUN_TEST(test_a_new_prompt_cuts_in_at_once_with_none_of_the_last_left);
    RUN_TEST(test_playing_the_same_prompt_again_starts_it_over);
    RUN_TEST(test_a_missing_prompt_is_nofile_and_leaves_silence);
    RUN_TEST(test_wav_files_in_every_form_the_prompts_can_take_play);
    RUN_TEST(test_a_data_size_past_the_files_end_or_a_part_frame_plays_only_whole_frames_there);
    RUN_TEST(test_chunks_after_the_samples_arent_played);
    RUN_TEST(test_wav_files_the_codec_cant_play_are_audio_and_leave_silence);
    RUN_TEST(test_files_that_arent_wav_are_audio);
    RUN_TEST(test_a_wav_is_read_up_to_its_16th_chunk_for_its_samples);
    RUN_TEST(test_a_chunk_size_fseek_cant_skip_is_audio);
    RUN_TEST(test_a_rate_the_codec_or_i2s_refuses_is_audio_and_is_set_again_next_time);
    RUN_TEST(test_i2s_not_starting_is_audio);
    RUN_TEST(test_a_read_failing_while_starting_is_audio_and_leaves_silence);
    RUN_TEST(test_a_read_failing_while_playing_stops_the_prompt_for_silence);
    RUN_TEST(test_an_i2s_write_failing_while_playing_stops_the_prompt);
    RUN_TEST(test_a_file_name_too_long_for_the_path_is_nofile);
    RUN_TEST(test_stop_plays_silence_at_once_and_closes_the_prompt);
    RUN_TEST(test_stop_with_nothing_playing_does_nothing);
    RUN_TEST(test_refilling_within_the_buffers_time_never_lets_it_run_dry);
    RUN_TEST(test_refilling_slower_than_the_buffers_time_lets_it_run_dry);
    RUN_TEST(test_every_prompt_on_the_sd_card_plays_and_gives_its_length);
    return UNITY_END();
}
