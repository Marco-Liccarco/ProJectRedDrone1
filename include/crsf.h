#ifndef CRSF_H //qui chat mi ha fatto notare mentre aggiungevo i commenti
#define CRSF_H//che questo header poteva essere incluso più volte, 
// quindi mi ha aggiunto queste due righe per evitare errori di compilazione

#include <vector>
#include <string>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <fcntl.h>      // open()
#include <unistd.h>     // read(), write(), close()
#include <termios.h>    // configurazione seriale
#include <string.h>
#include <errno.h>

// struttura per i valori Twist
using namespace std;
struct Twist
{
    double linear[3];
    double angular[3];
};
// legge twist.json da file
Twist readTwist(const string &filename);

// converte Twist + ARM in canali CRSF (11bit)
void filterVelocity(double &vx, double &vy);
vector<uint16_t> twistToChannels(const Twist &t, bool arm, bool usefilter);
static uint16_t computeThrottle(double linear_x, double vmax);
int init(const std::string &portname, int baudrate);
bool sendPacket(int serial_port, const vector<uint8_t> &packet);
// compressione 11 bit dei 16 canali
vector<uint8_t> packChannels(const vector<uint16_t> &ch);

// calcola CRC8 per il pacchetto CRSF
uint8_t crc8(const vector<uint8_t> &data);

// costruisce pacchetto completo CRSF
vector<uint8_t> buildCRSF(const vector<uint16_t> &channels);



#endif // CRSF_H