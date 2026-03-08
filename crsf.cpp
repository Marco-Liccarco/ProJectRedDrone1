#include "crsf.h"
#include <fstream>
#include <iostream>

// libreria JSON singolo header
#include <nlohmann/json.hpp>
//questa libreria è molto comoda per leggere e scrivere JSON in C++. 
// Qui la usiamo per leggere twist.json, che contiene 
// i valori linear e angular.z. 
// La libreria è disponibile su GitHub: https:\\github.com/nlohmann/json
using namespace std;

// legge linear e angular.z dal JSON
Twist readTwist(const string &filename)
{
    ifstream f(filename);
    if (!f) {
        cerr << "Errore: non posso aprire " << filename << "\n";
        exit(1);
    }

    nlohmann::json j;
    f >> j;//allora sopra legge il file 
    // e qui lo mette in un oggetto JSON chiamato "j".

    Twist t;
    for(int i = 0; i < 3; i++)
        t.linear[i] = j["twist"]["linear"][i];

    for(int i = 0; i < 3; i++)
        t.angular[i] = j["twist"]["angular"][i];

    return t;
}

// scala da [-1,1] a valori CRSF 11bit (172..1811)
static uint16_t scale(double v)
{
    int value = 992 + v * 820;
    if(value < 172)  value = 172;
    if(value > 1811) value = 1811;
    return static_cast<uint16_t>(value);
}

// riempie 16 canali, con ARM su AUX1
vector<uint16_t> twistToChannels(const Twist &t, bool arm)
{
    vector<uint16_t> ch(16, 992);//questo serve per crearte un vettore di 16 canali,
    //  inizializzati a 992 (il centro per i comandi RC).

    // i valori da file
    ch[0] = scale(t.angular[0]);  // roll (angular x)
    ch[1] = scale(t.angular[1]);  // pitch (angular y)
    ch[2] = scale(t.linear[2]);   // throttle
    ch[3] = scale(t.angular[2]);  // yaw (angular z dall file)

    // canale ARM: 172 = disarm, 1811 = arm
    ch[4] = arm ? 1811 : 172;
// questo non so se lo conosci ma mi sa disi, 
// ma qui stiamo praticamente facenndo un if 
    return ch;
}

// packing 11 bit (LSB first) dei 16 canali
vector<uint8_t> packChannels(const vector<uint16_t> &ch)
{
    vector<uint8_t> payload(22, 0);//questo serve per creare un vettore di 22 byte, 
    // inizializzati a 0.

    int bitIndex = 0;
    for(int i = 0; i < 16; i++) {
        uint32_t val = ch[i];
        for(int b = 0; b < 11; b++) {
            int byteIndex = bitIndex / 8;
            int bitOffset = bitIndex % 8;

            if(val & (1 << b))
                payload[byteIndex] |= (1 << bitOffset);

            bitIndex++;
        }
    }

    return payload;
}

// CRC8 standard usato da CRSF
//preso da https://github.com/tbs-fpv/tbs-crsf-spec/blob/main/crsf.md#crc

uint8_t crc8(const vector<uint8_t> &data)
{
    uint8_t crc = 0;
    for(uint8_t b : data) {
        crc ^= b;
        for(int i = 0; i < 8; i++) {
            if(crc & 0x80)
                crc = (crc << 1) ^ 0xD5;
            else
                crc <<= 1;
        }
    }
    return crc;
}

// costruisce pacchetto CRSF completo (indirizzo, length, type, payload, crc)
//sempre preso da https://github.com/tbs-fpv/tbs-crsf-spec/blob/main/crsf.md#crsf-packet-format
vector<uint8_t> buildCRSF(const vector<uint16_t> &channels)
{
    vector<uint8_t> packet;

    const uint8_t address = 0xC8; // indirizzo Flight Controller
    const uint8_t type    = 0x16; // CRSF_FRAMETYPE_RC_CHANNELS_PACKED :contentReference[oaicite:1]{index=1}

    vector<uint8_t> payload = packChannels(channels);

    uint8_t length = static_cast<uint8_t>(payload.size() + 2);

    packet.push_back(address);
    packet.push_back(length);
    packet.push_back(type);

    // inserisce i 22 byte di canali
    packet.insert(packet.end(), payload.begin(), payload.end());

    // calcola CRC solo su [type + payload]
    vector<uint8_t> crcData;
    crcData.push_back(type);
    crcData.insert(crcData.end(), payload.begin(), payload.end());

    packet.push_back(crc8(crcData));
    return packet;
}