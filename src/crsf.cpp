#include "crsf.h"


// libreria JSON singolo header
#include <nlohmann/json.hpp>
//questa libreria è molto comoda per leggere e scrivere JSON in C++. 
// Qui la usiamo per leggere twist.json, che contiene 
// i valori linear e angular.z. 
// La libreria è disponibile su GitHub: https:\\github.com/nlohmann/json




//rm -rf build && cmake -B build && cmake --build build && cd build/ && ./test_crsf 

// legge linear e angular.z dal JSON
#include <termios.h>
#include <unistd.h>
#include <fcntl.h>
#include <string.h>
#include <iostream>
#include <cmath>
using namespace std;


// -----------------------
// PARAMETRI DRONE
// -----------------------

const double vmax = 27.0;      // velocità massima drone (m/s)
const double pwm_offset = 120; // quanto inclinare a vmax
const double center_pwm = 1500;

static double filtered_vx = 0;
static double filtered_vy = 0;

const double FILTER = 0.2;
const double MAX_ACCEL = 0.3;

int init(const std::string &portname, int baudrate)
{
    int fd = open(portname.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
    if (fd < 0) {
        std::cout << "Errore apertura porta: " << strerror(errno) << "\n";
        return -1;
    }

    struct termios tty;
    
    memset(&tty, 0, sizeof tty);

    if (tcgetattr(fd, &tty) != 0) {
        std::cout << "tcgetattr fallita: " << strerror(errno) << "\n";
        close(fd);
        return -1;
    }

    // Imposta la velocità
    speed_t speed;
    switch (baudrate) {
        case 9600:   speed = B9600;   break;
        case 19200:  speed = B19200;  break;
        case 38400:  speed = B38400;  break;
        case 57600:  speed = B57600;  break;
        case 115200: speed = B115200; break;
        case 230400: speed = B230400; break;
        default:     speed = B115200;
    }
    cfsetospeed(&tty, speed);
    cfsetispeed(&tty, speed);

    // Configura l’UART: 8 bit, no parity, 1 stop bit
    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;  // 8 bit
    tty.c_cflag &= ~PARENB;                      // no parity
    tty.c_cflag &= ~CSTOPB;                      // 1 stop bit
    tty.c_cflag &= ~CRTSCTS;                     // no flow control
    tty.c_cflag |= (CLOCAL | CREAD);             // abilita RX e ignora modem control

    // Raw mode: nessuna elaborazione input/output
    tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    tty.c_iflag &= ~(IXON | IXOFF | IXANY);
    tty.c_oflag &= ~OPOST;

    // Applica impostazioni
    tcflush(fd, TCIFLUSH);
    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        std::cout << "tcsetattr fallita: " << strerror(errno) << "\n";
        close(fd);
        return -1;
    }

    return fd;
}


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

void filterVelocity(double &vx, double &vy)
{
    // Low-pass filter
    filtered_vx = filtered_vx + FILTER * (vx - filtered_vx);
    filtered_vy = filtered_vy + FILTER * (vy - filtered_vy);

    // Acceleration limiter
    if(filtered_vx - vx > MAX_ACCEL) filtered_vx = vx + MAX_ACCEL;
    if(filtered_vx - vx < -MAX_ACCEL) filtered_vx = vx - MAX_ACCEL;

    if(filtered_vy - vy > MAX_ACCEL) filtered_vy = vy + MAX_ACCEL;
    if(filtered_vy - vy < -MAX_ACCEL) filtered_vy = vy - MAX_ACCEL;

    vx = filtered_vx;
    vy = filtered_vy;
}

vector<uint16_t> twistToChannels(const Twist &t, bool arm, bool use_filter)
{
    vector<uint16_t> ch(16, 992);

    double K = pwm_offset / vmax;

    // -----------------------
    // LETTURA TWIST
    // -----------------------

    double vx = t.linear[0];
    double vy = t.linear[1];
    double vz = t.linear[2];
    double wz = t.angular[2];

    // -----------------------
    // FILTRO VELOCITA
    // -----------------------

    if(use_filter)
    {
        filterVelocity(vx, vy);
    }
    // -----------------------
    // LIMITAZIONE VELOCITA
    // -----------------------

    if(vx > vmax) vx = vmax;
    if(vx < -vmax) vx = -vmax;

    if(vy > vmax) vy = vmax;
    if(vy < -vmax) vy = -vmax;

    // -----------------------
    // VELOCITA → PWM
    // -----------------------

    double pitch_pwm = center_pwm - vx * K;
    double roll_pwm  = center_pwm + vy * K;
    double yaw_pwm   = center_pwm + wz * 100;

    // -----------------------
    // CALCOLO ANGOLI
    // -----------------------

    double pitch_angle = (pitch_pwm - center_pwm) * 30.0 / 500.0;
    double roll_angle  = (roll_pwm  - center_pwm) * 30.0 / 500.0;

    pitch_angle *= M_PI / 180.0;
    roll_angle  *= M_PI / 180.0;

    double total_angle = sqrt(pitch_angle*pitch_angle + roll_angle*roll_angle);

    // -----------------------
    // THROTTLE CON COMPENSAZIONE
    // -----------------------

    double hover_pwm = 1500;

    double throttle_pwm = hover_pwm / cos(total_angle);

    // -----------------------
    // LIMITI PWM
    // -----------------------

    auto clamp = [](double v)
    {
        if(v < 1000) v = 1000;
        if(v > 2000) v = 2000;
        return v;
    };

    pitch_pwm = clamp(pitch_pwm);
    roll_pwm  = clamp(roll_pwm);
    yaw_pwm   = clamp(yaw_pwm);
    throttle_pwm = clamp(throttle_pwm);

    // -----------------------
    // PWM → CRSF
    // -----------------------

    auto pwm_to_crsf = [](double pwm)
    {
        return (uint16_t)(172 + (pwm - 1000) * (1811 - 172) / 1000);
    };

    ch[0] = pwm_to_crsf(roll_pwm);
    ch[1] = pwm_to_crsf(pitch_pwm);
    ch[2] = pwm_to_crsf(yaw_pwm);
    ch[3] = pwm_to_crsf(throttle_pwm);

    // ARM switch
    ch[4] = arm ? 1811 : 172;

    return ch;
}
static uint16_t computeThrottle(double linear_x, double vmax)
{
    // lineare 0..1 -> throttle min..max (172..1811)
    // vx = velocità desiderata, vmax = velocità massima
    double ratio = linear_x / vmax;  // rapporto della velocità richiesta vs max
    if(ratio > 1) ratio = 1;
    if(ratio < -1) ratio = -1;

    // scala da -1..1 a 172..1811
    return 992 + ratio * 820; 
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

bool sendPacket(int serial_port, const vector<uint8_t> &packet)
{
    int n = write(serial_port, packet.data(), packet.size());

    if(n < 0){
        std::cout << "Errore scrittura seriale\n";
        return false;
    }

    return true;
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