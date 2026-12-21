#ifndef SOCIAL_INTERFACES__AUDIO__AUDIO_PLAYER_HPP_
#define SOCIAL_INTERFACES__AUDIO__AUDIO_PLAYER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

struct Mix_Chunk;

namespace social_interfaces::audio
{

class IAudioBackend
{
public:
  virtual ~IAudioBackend() = default;

  virtual bool initialize(const std::string & preferred_driver, std::string * error_out) = 0;
  virtual void shutdown() = 0;
  virtual bool preload(const std::string & sign_id, const std::string & file_path, std::string * error_out) = 0;
  virtual bool play(const std::string & sign_id, double volume, bool loop) = 0;
  virtual void stop() = 0;
  virtual bool isPlaying() const = 0;
  virtual void setMasterVolume(double volume) = 0;
  virtual double masterVolume() const = 0;
  virtual std::string activeDriver() const = 0;
  virtual void releaseDeviceIfIdle() {}
};

/**
 * @brief Lightweight no-op audio backend for unit tests and headless CI.
 */
class NullAudioBackend : public IAudioBackend
{
public:
  bool initialize(const std::string & preferred_driver, std::string * error_out) override;
  void shutdown() override;
  bool preload(const std::string & sign_id, const std::string & file_path, std::string * error_out) override;
  bool play(const std::string & sign_id, double volume, bool loop) override;
  void stop() override;
  bool isPlaying() const override;
  void setMasterVolume(double volume) override;
  double masterVolume() const override;
  std::string activeDriver() const override;

  // Test helpers
  void setPlaying(bool playing);
  int playCount() const;
  int stopCount() const;
  std::string lastSignId() const;
  double lastVolume() const;
  bool lastLoop() const;

private:
  mutable std::mutex mutex_;
  std::unordered_map<std::string, std::string> loaded_;
  bool initialized_{false};
  bool playing_{false};
  double master_volume_{1.0};
  int play_count_{0};
  int stop_count_{0};
  std::string last_sign_id_;
  double last_volume_{0.0};
  bool last_loop_{false};
};

/**
 * @brief SDL2_mixer backend configured strictly for non-exclusive shared audio.
 *
 * When preferred_driver is "auto", it tries "pulseaudio" first (which mixes
 * through PulseAudio / pipewire-pulse without taking an exclusive ALSA lock)
 * and falls back to "dummy" if no audio server is reachable. It never forces
 * exclusive ALSA hw:* access.
 */
class SdlMixerAudioBackend : public IAudioBackend
{
public:
  SdlMixerAudioBackend() = default;
  ~SdlMixerAudioBackend() override;

  bool initialize(const std::string & preferred_driver, std::string * error_out) override;
  void shutdown() override;
  bool preload(const std::string & sign_id, const std::string & file_path, std::string * error_out) override;
  bool play(const std::string & sign_id, double volume, bool loop) override;
  void stop() override;
  bool isPlaying() const override;
  void setMasterVolume(double volume) override;
  double masterVolume() const override;
  std::string activeDriver() const override;
  void releaseDeviceIfIdle() override;

  void setReleaseOnIdle(bool enable) { release_on_idle_ = enable; }

private:
  bool openMixerWithDriver(const std::string & driver, std::string * error_out);
  void closeMixerKeepPaths();
  bool ensureOpen();

  mutable std::mutex mutex_;
  bool initialized_{false};
  bool device_open_{false};
  bool release_on_idle_{false};
  double master_volume_{1.0};
  std::string active_driver_{"none"};
  std::unordered_map<std::string, std::string> sign_paths_;
  std::unordered_map<std::string, Mix_Chunk *> chunks_;
  static constexpr int kDedicatedChannel = 0;
};

}  // namespace social_interfaces::audio

#endif  // SOCIAL_INTERFACES__AUDIO__AUDIO_PLAYER_HPP_

