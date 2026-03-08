#ifndef CRSF_H //qui chat mi ha fatto notare mentre aggiungevo i commenti
#define CRSF_H//che questo header poteva essere incluso più volte, 
// quindi mi ha aggiunto queste due righe per evitare errori di compilazione

#include <vector>
#include <string>
#include <cstdint>

// struttura per i valori Twist
struct Twist
{
    double linear[3];
    double angular[3];
};

// legge twist.json da file
Twist readTwist(const std::string &filename);

// converte Twist + ARM in canali CRSF (11bit)
std::vector<uint16_t> twistToChannels(const Twist &t, bool arm);

// compressione 11 bit dei 16 canali
std::vector<uint8_t> packChannels(const std::vector<uint16_t> &ch);

// calcola CRC8 per il pacchetto CRSF
uint8_t crc8(const std::vector<uint8_t> &data);

// costruisce pacchetto completo CRSF
std::vector<uint8_t> buildCRSF(const std::vector<uint16_t> &channels);

#endif // CRSF_H