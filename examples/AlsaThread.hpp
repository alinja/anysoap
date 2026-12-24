#ifndef ANYSOAP_ALSA_THREAD_HPP
#define ANYSOAP_ALSA_THREAD_HPP

#include <alsa/asoundlib.h>
#include <vector>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <string>

class AlsaThread {
public:
    AlsaThread(const std::string& device = "default", unsigned int rate = 44100, unsigned int channels = 2);
    ~AlsaThread();

    AlsaThread(const AlsaThread&) = delete;
    AlsaThread& operator=(const AlsaThread&) = delete;

    bool start();
    void stop();

    void add_samples(const std::vector<int16_t>& samples);

private:
    void run();
    bool init_alsa();

    std::string m_deviceName;
    unsigned int m_sampleRate;
    unsigned int m_channels;
    snd_pcm_t* m_pcmHandle{nullptr};

    std::thread m_workerThread;
    std::atomic<bool> m_running{false};
    std::vector<int16_t> m_buffer;
    std::mutex m_bufferMutex;
    std::condition_variable m_cv;
};
#endif // ANYSOAP_ALSA_THREAD_HPP
