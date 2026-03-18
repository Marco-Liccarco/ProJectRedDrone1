#ifndef CRSF_H
#define CRSF_H

#include <vector>
#include <string>
#include <cstdint>

// Usiamo std in modo granulare per evitare conflitti in progetti grandi, 
// ma mantengo la tua struttura per semplicità.
using namespace std;

// Struttura per i valori Twist (linear e angular)
struct Twist {
    double linear[3];
    double angular[3];
};

// -----------------------
// SERIAL & INIT
// -----------------------
// Inizializza la seriale a 420000 baud usando termios2 (baudrate custom)
int initSerial(const string &portname);

// Invia il pacchetto CRSF binario sulla porta seriale aperta
bool sendPacket(const vector<uint8_t> &packet);

// -----------------------
// LETTURA & FILTRO
// -----------------------
// Legge i dati di movimento da un file JSON (usa nlohmann/json)
Twist readTwist(const string &filename);

// -----------------------
// LOGICA CRSF
// -----------------------
// Converte Twist + stato ARM in 16 canali CRSF a 11 bit
//vector<uint16_t> twistToChannels(const Twist &t, bool arm);
vector<uint16_t> twistToChannels(const Twist &t,double vmax,double wmax,double current_yaw,double dt,bool arm,double ch5,double ch6, double ch7);


// Impacchetta i 16 canali (11 bit l'uno) in un buffer di 22 byte (standard CRSF)
vector<uint8_t> packChannels(const vector<uint16_t> &ch);

// Calcola il CRC8 (polinomio 0xD5) necessario per il protocollo CRSF
uint8_t crc8(const vector<uint8_t> &data);

// Costruisce il pacchetto finale: [Addr][Len][Type][Payload][CRC]
vector<uint8_t> buildCRSF(const vector<uint16_t> &channels);

#endif // CRSF_H
