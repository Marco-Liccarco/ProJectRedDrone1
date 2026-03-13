#ifndef CRSF_H
#define CRSF_H

#include <vector>
#include <string>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <fcntl.h>      // open()
#include <unistd.h>     // read(), write(), close()
#include <string.h>
#include <errno.h>

// libreria esterna seriale
#include "serialib.h"

// struttura per i valori Twist
using namespace std;
struct Twist
{
    double linear[3];
    double angular[3];
};

// -----------------------
// LETTURA TWIST
// -----------------------
// legge twist.json da file
Twist readTwist(const string &filename);

// -----------------------
// FILTRO VELOCITA
// -----------------------
// filtra velocità vx/vy per evitare scatti
void filterVelocity(double &vx, double &vy);

// -----------------------
// CONVERSIONE TWIST → CANALI CRSF
// -----------------------
// converte Twist + ARM in canali CRSF (11bit)
vector<uint16_t> twistToChannels(const Twist &t, bool arm, bool use_filter);

// funzione helper per throttle lineare
static uint16_t computeThrottle(double linear_x, double vmax);

// -----------------------
// SERIAL INIT CON SERIALIB
// -----------------------
// inizializza seriale a 420000 baud usando serialib
int initSerial(const string &portname);

// -----------------------
// INVIO PACCHETTO
// -----------------------
// invia pacchetto CRSF tramite serialib
bool sendPacket(const vector<uint8_t> &packet);

// -----------------------
// COMPRESSIONE CANALI
// -----------------------
// packing 11 bit dei 16 canali
vector<uint8_t> packChannels(const vector<uint16_t> &ch);

// -----------------------
// CRC
// -----------------------
// calcola CRC8 per il pacchetto CRSF
uint8_t crc8(const vector<uint8_t> &data);

// -----------------------
// BUILD PACCHETTO CRSF
// -----------------------
// costruisce pacchetto completo CRSF
vector<uint8_t> buildCRSF(const vector<uint16_t> &channels);

#endif // CRSF_H