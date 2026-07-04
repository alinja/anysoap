#include "AlsaThread.hpp"
#include <iostream>

AlsaThread::AlsaThread(const std::string& device, unsigned int rate, unsigned int channels)
    : m_deviceName(device), m_sampleRate(rate), m_channels(channels) {}

AlsaThread::~AlsaThread() {
    stop();
}

bool AlsaThread::initAlsa() {
    int err;
    if ((err = snd_pcm_open(&m_pcmHandle, m_deviceName.c_str(), SND_PCM_STREAM_PLAYBACK, 0)) < 0) {
		throw std::runtime_error("Alsa open error");
        //return false;
    }

    if ((err = snd_pcm_set_params(m_pcmHandle,
                                  SND_PCM_FORMAT_S16_LE,
                                  SND_PCM_ACCESS_RW_INTERLEAVED,
                                  m_channels,
                                  m_sampleRate,
                                  1,
                                  200000)) < 0) {
		throw std::runtime_error("Alsa set_param error");
        snd_pcm_close(m_pcmHandle);
        m_pcmHandle = nullptr;
        //return false;
    }
    return true;
}

bool AlsaThread::start() {
    if (m_running) return true;
    if (!initAlsa()) return false;

    m_running = true;
    m_workerThread = std::thread(&AlsaThread::run, this);
    return true;
}

void AlsaThread::stop() {
    if (!m_running) return;

    m_running = false;
    m_cv.notify_all();

    if (m_workerThread.joinable()) {
        m_workerThread.join();
    }

    if (m_pcmHandle) {
        snd_pcm_drain(m_pcmHandle);
        snd_pcm_close(m_pcmHandle);
        m_pcmHandle = nullptr;
    }
}

void AlsaThread::addSamples(const std::vector<int16_t>& samples) {
    if (samples.empty()) return;

    {
        std::lock_guard<std::mutex> lock(m_bufferMutex);
        m_buffer.insert(m_buffer.end(), samples.begin(), samples.end());
    }
    m_cv.notify_one();
}

void AlsaThread::run() {
    std::vector<int16_t> localBuffer;
    localBuffer.reserve(4096); 

    while (m_running) {
        {
            std::unique_lock<std::mutex> lock(m_bufferMutex);
            m_cv.wait(lock, [this] { return !m_buffer.empty() || !m_running; });

            if (!m_running && m_buffer.empty()) {
                break;
            }

            localBuffer.swap(m_buffer);
        }

        snd_pcm_uframes_t frames = localBuffer.size() / m_channels;
        size_t offset = 0;

        while (frames > 0 && m_running) {
            snd_pcm_sframes_t written = snd_pcm_writei(m_pcmHandle, &localBuffer[offset], frames);

            if (written < 0) {
                written = snd_pcm_recover(m_pcmHandle, written, 0);
                if (written < 0) {
                    //std::cerr << "ALSA: Kirjoitusvirheestä palautuminen epäonnistui: " 
                    //          << snd_strerror(written) << std::endl;
                    break;
                }
            } else {
                frames -= written;
                offset += written * m_channels;
            }
        }
        localBuffer.clear();
    }
}
