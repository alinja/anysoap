#include "AlsaThread.hpp"
#include <iostream>
#include <cmath>
#include <chrono>

int main() {
    const unsigned int sampleRate = 48000;
    const unsigned int channels = 2;
    const double frequency = 440.0; // 440 Hz (A4-sävel)
    const double amplitude = 0.5;   // Äänenvoimakkuus (0.0 - 1.0)

    // Alustetaan ALSA-säie oletuslaitteelle
    AlsaThread audio("default", sampleRate, channels);
    
    std::cout << "Käynnistetään ALSA-säie..." << std::endl;
    if (!audio.start()) {
		throw std::runtime_error("Alsa start failedd");
        return 1;
    }

    std::cout << "Toistetaan 440 Hz siniaaltoa 5 sekuntia..." << std::endl;

    // Generoidaan dataa 100 millisekunnin paloissa (chunk), jotta toisto on sulavaa
    const double chunkSizeSeconds = 0.01;
    const size_t samplesPerChunk = static_cast<size_t>(sampleRate * chunkSizeSeconds);
    
    double phase = 0.0;
    const double phaseIncrement = (2.0 * M_PI * frequency) / sampleRate;

    auto startTime = std::chrono::steady_clock::now();

    while (true) {
        // Tarkistetaan onko 5 sekuntia kulunut
        auto currentTime = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(currentTime - startTime).count();
        if (elapsed >= 5) {
            break;
        }

        // Luodaan uusi palanen siniaaltoa
        std::vector<int16_t> chunk;
        chunk.reserve(samplesPerChunk * channels);

        for (size_t i = 0; i < samplesPerChunk; ++i) {
            // Lasketaan siniaallon arvo ja skaalataan se 16-bittiseksi (short)
            int16_t sampleValue = static_cast<int16_t>(sin(phase) * amplitude * 32767.0);
            
            // Monistetaan sama näyte kaikille kanaville (interleaved stereo)
            for (unsigned int ch = 0; ch < channels; ++ch) {
                chunk.push_back(sampleValue);
            }

            // Päivitetään vaihe ja pidetään se välillä [0, 2*PI] tarkkuuden vuoksi
            phase += phaseIncrement;
            if (phase >= 2.0 * M_PI) {
                phase -= 2.0 * M_PI;
            }
        }

        // Lähetetään palanen toistettavaksi
        audio.addSamples(chunk);

        // Odotetaan hetki ennen seuraavan palan syöttämistä, ettei prosessori kuormitu liikaa
        std::this_thread::sleep_for(std::chrono::milliseconds((int)(chunkSizeSeconds*900.0)));
    }

    std::cout << "Pysäytetään toisto..." << std::endl;
    audio.stop();
    std::cout << "Valmis." << std::endl;

    return 0;
}
