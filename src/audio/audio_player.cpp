#include "social_interfaces/audio/audio_player.hpp"

#include <SDL2/SDL.h>
#include <SDL2/SDL_mixer.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <vector>

namespace social_interfaces::audio
{

// --- NullAudioBackend ---

bool NullAudioBackend::initialize(const std::string & preferred_driver, std::string * /*error_out*/)
{
  std::lock_guard<std::mutex> lock(mutex_);
  (void)preferred_driver;
  initialized_ = true;
  return true;
}

void NullAudioBackend::shutdown()
{
  std::lock_guard<std::mutex> lock(mutex_);
  playing_ = false;
  initialized_ = false;
}

bool NullAudioBackend::preload(
  const std::string & sign_id,
  const std::string & file_path,
  std::string * /*error_out*/)
{
  std::lock_guard<std::mutex> lock(mutex_);
  loaded_[sign_id] = file_path;
  return true;
}

bool NullAudioBackend::play(const std::string & sign_id, double volume, bool loop)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!initialized_ || loaded_.find(sign_id) == loaded_.end()) {
    return false;
  }
  playing_ = true;
  play_count_++;
  last_sign_id_ = sign_id;
  last_volume_ = std::clamp(volume * master_volume_, 0.0, 1.0);
  last_loop_ = loop;
  return true;
}

void NullAudioBackend::stop()
{
  std::lock_guard<std::mutex> lock(mutex_);
  playing_ = false;
  stop_count_++;
}

bool NullAudioBackend::isPlaying() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return playing_;
}

void NullAudioBackend::setMasterVolume(double volume)
{
  std::lock_guard<std::mutex> lock(mutex_);
  master_volume_ = std::clamp(volume, 0.0, 1.0);
}

double NullAudioBackend::masterVolume() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return master_volume_;
}

std::string NullAudioBackend::activeDriver() const
{
  return "null";
}

void NullAudioBackend::setPlaying(bool playing)
{
  std::lock_guard<std::mutex> lock(mutex_);
  playing_ = playing;
}

int NullAudioBackend::playCount() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return play_count_;
}

int NullAudioBackend::stopCount() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return stop_count_;
}

std::string NullAudioBackend::lastSignId() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return last_sign_id_;
}

double NullAudioBackend::lastVolume() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return last_volume_;
}

bool NullAudioBackend::lastLoop() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return last_loop_;
}

// --- SdlMixerAudioBackend ---

SdlMixerAudioBackend::~SdlMixerAudioBackend()
{
  shutdown();
}

bool SdlMixerAudioBackend::openMixerWithDriver(
  const std::string & driver,
  std::string * error_out)
{
  // Set driver explicitly before SDL_Init(SDL_INIT_AUDIO).
  // Never select exclusive ALSA hw devices; PulseAudio/PipeWire share the sink.
  if (setenv("SDL_AUDIODRIVER", driver.c_str(), 1) != 0) {
    if (error_out) {
      *error_out = "Failed to set SDL_AUDIODRIVER=" + driver;
    }
    return false;
  }

  if (SDL_InitSubSystem(SDL_INIT_AUDIO) != 0) {
    if (error_out) {
      *error_out = "SDL_InitSubSystem(SDL_INIT_AUDIO) failed with driver '" + driver +
        "': " + SDL_GetError();
    }
    return false;
  }

  // Open stereo 44.1 kHz 16-bit signed audio with 1024-sample buffer (~23 ms latency).
  if (Mix_OpenAudio(44100, AUDIO_S16SYS, 2, 1024) != 0) {
    if (error_out) {
      *error_out = "Mix_OpenAudio failed with driver '" + driver + "': " + Mix_GetError();
    }
    SDL_QuitSubSystem(SDL_INIT_AUDIO);
    return false;
  }

  Mix_AllocateChannels(2);
  active_driver_ = SDL_GetCurrentAudioDriver() ? SDL_GetCurrentAudioDriver() : driver;
  device_open_ = true;
  return true;
}

bool SdlMixerAudioBackend::initialize(
  const std::string & preferred_driver,
  std::string * error_out)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (initialized_) {
    return true;
  }

  std::vector<std::string> candidates;
  if (preferred_driver.empty() || preferred_driver == "auto") {
    // Prefer shared sound servers only (no direct exclusive ALSA lock).
    candidates = {"pulseaudio", "pipewire", "dummy"};
  } else {
    candidates = {preferred_driver};
    if (preferred_driver != "dummy") {
      candidates.push_back("dummy");
    }
  }

  std::string last_err;
  for (const auto & driver : candidates) {
    if (openMixerWithDriver(driver, &last_err)) {
      initialized_ = true;
      return true;
    }
  }

  if (error_out) {
    *error_out = last_err.empty() ? "No SDL audio driver could be initialized" : last_err;
  }
  return false;
}

void SdlMixerAudioBackend::closeMixerKeepPaths()
{
  if (!device_open_) {
    return;
  }
  Mix_HaltChannel(-1);
  for (auto & kv : chunks_) {
    if (kv.second != nullptr) {
      Mix_FreeChunk(kv.second);
    }
  }
  chunks_.clear();
  Mix_CloseAudio();
  SDL_QuitSubSystem(SDL_INIT_AUDIO);
  device_open_ = false;
}

bool SdlMixerAudioBackend::ensureOpen()
{
  if (device_open_) {
    return true;
  }
  std::string err;
  if (!openMixerWithDriver(active_driver_, &err)) {
    return false;
  }
  for (const auto & kv : sign_paths_) {
    Mix_Chunk * chunk = Mix_LoadWAV(kv.second.c_str());
    if (chunk != nullptr) {
      chunks_[kv.first] = chunk;
    }
  }
  return true;
}

void SdlMixerAudioBackend::shutdown()
{
  std::lock_guard<std::mutex> lock(mutex_);
  closeMixerKeepPaths();
  sign_paths_.clear();
  initialized_ = false;
}

bool SdlMixerAudioBackend::preload(
  const std::string & sign_id,
  const std::string & file_path,
  std::string * error_out)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!initialized_ || !ensureOpen()) {
    if (error_out) {
      *error_out = "Audio backend is not initialized";
    }
    return false;
  }

  Mix_Chunk * chunk = Mix_LoadWAV(file_path.c_str());
  if (chunk == nullptr) {
    if (error_out) {
      *error_out = "Mix_LoadWAV failed for '" + file_path + "': " + Mix_GetError();
    }
    return false;
  }

  auto existing = chunks_.find(sign_id);
  if (existing != chunks_.end() && existing->second != nullptr) {
    Mix_FreeChunk(existing->second);
  }
  chunks_[sign_id] = chunk;
  sign_paths_[sign_id] = file_path;
  return true;
}

bool SdlMixerAudioBackend::play(const std::string & sign_id, double volume, bool loop)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!initialized_ || !ensureOpen()) {
    return false;
  }
  auto it = chunks_.find(sign_id);
  if (it == chunks_.end() || it->second == nullptr) {
    return false;
  }

  // Immediate deterministic preemption on the dedicated channel (<1 ms).
  Mix_HaltChannel(kDedicatedChannel);

  const double eff = std::clamp(volume * master_volume_, 0.0, 1.0);
  const int sdl_vol = static_cast<int>(std::lround(eff * MIX_MAX_VOLUME));
  Mix_Volume(kDedicatedChannel, sdl_vol);

  const int loops = loop ? -1 : 0;
  return Mix_PlayChannel(kDedicatedChannel, it->second, loops) >= 0;
}

void SdlMixerAudioBackend::stop()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!device_open_) {
    return;
  }
  Mix_HaltChannel(kDedicatedChannel);
}

bool SdlMixerAudioBackend::isPlaying() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!device_open_) {
    return false;
  }
  return Mix_Playing(kDedicatedChannel) != 0;
}

void SdlMixerAudioBackend::setMasterVolume(double volume)
{
  std::lock_guard<std::mutex> lock(mutex_);
  master_volume_ = std::clamp(volume, 0.0, 1.0);
  if (device_open_ && Mix_Playing(kDedicatedChannel) != 0) {
    const int sdl_vol = static_cast<int>(std::lround(master_volume_ * MIX_MAX_VOLUME));
    Mix_Volume(kDedicatedChannel, sdl_vol);
  }
}

double SdlMixerAudioBackend::masterVolume() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return master_volume_;
}

std::string SdlMixerAudioBackend::activeDriver() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return active_driver_;
}

void SdlMixerAudioBackend::releaseDeviceIfIdle()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!release_on_idle_ || !device_open_) {
    return;
  }
  if (Mix_Playing(kDedicatedChannel) == 0) {
    closeMixerKeepPaths();
  }
}

}  // namespace social_interfaces::audio

