#include "crsf.h"
#include <nlohmann/json.hpp>
#include <iostream>
#include <vector>
#include <cmath>
#include <fstream>
#include <errno.h>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <termios.h>  // Header standard per le costanti CS8, PARENB, ecc.

// --- DEFINIZIONE MANUALE TERMIOS2 PER EVITARE CONFLITTI ---
// Usiamo termios2 solo per il baudrate custom (420000)
struct termios2 {
    unsigned int c_iflag;
    unsigned int c_oflag;
    unsigned int c_cflag;
    unsigned int c_lflag;
    unsigned char c_line;
    unsigned char c_cc[19]; // Dimensione standard per ARM64
    unsigned int c_ispeed;
    unsigned int c_ospeed;
};

#ifndef BOTHER
#define BOTHER 0010000
#endif
#ifndef TCGETS2
#define TCGETS2 _IOR('T', 0x2A, struct termios2)
#endif
#ifndef TCSETS2
#define TCSETS2 _IOW('T', 0x2B, struct termios2)
#endif
// ---------------------------------------------------------

using namespace std;


// -----------------------
// PARAMETRI DRONE
// -----------------------
const double vmax = 27.0;
const double pwm_offset = 120;
const double center_pwm = 1500;

static double filtered_vx = 0;
static double filtered_vy = 0;
const double FILTER = 0.2;
const double MAX_ACCEL = 0.3;

// File descriptor per la seriale
static int serial_fd = -1;

// -----------------------
// SERIAL INIT (BAUDRATE CUSTOM)
// -----------------------


int initSerial(const string &portname) {
    // Apertura device
    serial_fd = open(portname.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
    if (serial_fd == -1) {
        cerr << "Errore apertura " << portname << ": " << strerror(errno) << "\n";
        return -1;
    }

    // Configurazione baudrate non standard (420000) tramite termios2
    struct termios2 tio;
    if (ioctl(serial_fd, TCGETS2, &tio) < 0) {
        cerr << "Errore TCGETS2: " << strerror(errno) << "\n";
        return -1;
    }

    tio.c_cflag &= ~CBAUD;
    tio.c_cflag |= BOTHER;
    tio.c_ispeed = 420000;
    tio.c_ospeed = 420000;

    // Configurazione standard 8N1
    tio.c_cflag &= ~PARENB; // No parità
    tio.c_cflag &= ~CSTOPB; // 1 stop bit
    tio.c_cflag &= ~CSIZE;  // Pulisce maschera bit
    tio.c_cflag |= CS8;     // 8 bit dati
    
    // Disabilita controllo di flusso e processing input/output
    tio.c_iflag = 0;
    tio.c_oflag = 0;
    tio.c_lflag = 0;

    if (ioctl(serial_fd, TCSETS2, &tio) < 0) {
        cerr << "Errore TCSETS2 (impostazione baudrate): " << strerror(errno) << "\n";
        return -1;
    }

    return 0;
}

bool sendPacket(const vector<uint8_t> &packet) {
    if (serial_fd < 0 || packet.empty()) return false;
    
    ssize_t n = write(serial_fd, packet.data(), packet.size());
    
    if(n != (ssize_t)packet.size()) {
        cerr << "Errore scrittura: inviati " << n << " byte\n";
        return false;
    }
    return true;
}

// -----------------------
// LOGICA CRSF (Invariata)
// -----------------------

Twist readTwist(const string &filename) {
    ifstream f(filename);
    if (!f) { cerr << "Errore apertura " << filename << "\n"; exit(1); }
    nlohmann::json j;
    f >> j;
    Twist t;
    for(int i = 0; i < 3; i++) t.linear[i] = j["twist"]["linear"][i];
    for(int i = 0; i < 3; i++) t.angular[i] = j["twist"]["angular"][i];
    return t;
}

/*vector<uint16_t> twistToChannels(const Twist &t, bool arm) {
    vector<uint16_t> ch(16, 992);
    double vx = t.linear[0], vy = t.linear[1], wz = t.angular[2];
    

    double pitch_pwm = center_pwm - vx * (pwm_offset / vmax);
    double roll_pwm  = center_pwm + vy * (pwm_offset / vmax);
    double yaw_pwm   = center_pwm + wz * 100;

    auto clamp = [](double v) { return (v < 1000) ? 1000 : (v > 2000 ? 2000 : v); };
    auto pwm_to_crsf = [](double pwm) { return (uint16_t)(172 + (pwm - 1000) * 1639 / 1000); };

    ch[0] = pwm_to_crsf(clamp(roll_pwm));
    ch[1] = pwm_to_crsf(clamp(pitch_pwm));
    ch[2] = pwm_to_crsf(clamp(yaw_pwm));
    ch[3] = pwm_to_crsf(clamp(1500));
    ch[4] = arm ? 1811 : 172;
    
    cout << "ch[0]" << ch[0] << endl;
    cout << "ch[1]" << ch[1] << endl;
    cout << "ch[2]" << ch[2] << endl;
    cout << "ch[3]" << ch[3] << endl;
    cout << "ch[4]" << ch[4] << endl;
    return ch;
}*/

#include <cmath>
#include <vector>
using namespace std;

vector<uint16_t> twistToChannels(
    const Twist &t,
    double vmax,
    double wmax,
    double current_yaw,
    double dt,            // tempo tra chiamate (IMPORTANTISSIMO)
    bool arm,
    double ch5,
    double ch6,
    double ch7
)
{
    vector<uint16_t> ch(16, 1500);

    const double g = 9.81;

    // -----------------------
    // PARAMETRI TUNING
    // -----------------------
    const double T_hover = 0.5; //throtthe necessaria per l'hover
    const double kz = 0.3; //guadagno per contrastare la caduta del drone causa gravità

    const double amax_xy = 5.0;   // m/s^2
    const double amax_z  = 3.0;
    const double amax_yaw = 2.0;  // rad/s^2

    // -----------------------
    // STATO (mantiene memoria)
    // -----------------------
    static double vx_prev = 0;
    static double vy_prev = 0;
    static double vz_prev = 0;
    static double wz_prev = 0;

    // -----------------------
    // INPUT ROS (raw)
    // -----------------------
    double vx_w = t.linear[0];
    double vy_w = t.linear[1];
    double vz   = t.linear[2];
    double wz   = t.angular[2];

    if (!isfinite(wz)) wz = 0;

    // -----------------------
    // SOFT LIMIT (tanh)
    // -----------------------
    vx_w = vmax * tanh(vx_w / vmax);
    vy_w = vmax * tanh(vy_w / vmax);
    vz   = vmax * tanh(vz   / vmax);
    wz   = wmax * tanh(wz   / wmax);

    // -----------------------
    // RATE LIMIT (accelerazione)
    // -----------------------
    auto rateLimit = [&](double v, double v_prev, double amax) {
        double dv = v - v_prev;
        double max_dv = amax * dt;

        if (dv > max_dv) dv = max_dv;
        if (dv < -max_dv) dv = -max_dv;

        return v_prev + dv;
    };

    vx_w = rateLimit(vx_w, vx_prev, amax_xy);
    vy_w = rateLimit(vy_w, vy_prev, amax_xy);
    vz   = rateLimit(vz,   vz_prev, amax_z);
    wz   = rateLimit(wz,   wz_prev, amax_yaw);

    // salva stato
    vx_prev = vx_w;
    vy_prev = vy_w;
    vz_prev = vz;
    wz_prev = wz;

    // -----------------------
    // WORLD → BODY
    // -----------------------
    double vx =  vx_w * cos(current_yaw) + vy_w * sin(current_yaw);
    double vy = -vx_w * sin(current_yaw) + vy_w * cos(current_yaw);

    // -----------------------
    // NORMALIZZAZIONE [-1,1]
    // -----------------------
    double vx_n = vx / vmax;
    double vy_n = vy / vmax;
    double vz_n = vz / vmax;
    double yaw_n = wz / wmax;

    auto clamp = [](double v, double min, double max) {
        return std::max(min, std::min(max, v));
    };

    vx_n = clamp(vx_n, -1.0, 1.0);
    vy_n = clamp(vy_n, -1.0, 1.0);
    vz_n = clamp(vz_n, -1.0, 1.0);
    yaw_n = clamp(yaw_n, -1.0, 1.0);

    // -----------------------
    // ANGOLI (fisica)
    // -----------------------
    double theta_max = atan(vmax / g);

    double pitch = theta_max * vx_n;
    double roll  = theta_max * vy_n;

    // -----------------------
    // THROTTLE
    // -----------------------
    double throttle = T_hover + kz * vz_n;

    double cos_corr = cos(roll) * cos(pitch);
    if (cos_corr < 0.1) cos_corr = 0.1;

    throttle /= cos_corr;
    throttle = clamp(throttle, 0.0, 1.0);

    // -----------------------
    // NORMALIZZA per RC [0,1]
    // -----------------------
    auto to01 = [](double v) {
        return (v + 1.0) * 0.5;
    };

    double pitch_rc = to01(pitch / theta_max);
    double roll_rc  = to01(roll  / theta_max);
    double yaw_rc   = to01(yaw_n);
    double thr_rc   = throttle;

    // -----------------------
    // PWM CRSF
    // -----------------------
    auto toPWM = [](double v) {
        return (uint16_t)(172 + v * 1640);
    };

    ch[0] = toPWM(pitch_rc);
    ch[1] = toPWM(roll_rc);
    ch[2] = toPWM(thr_rc);
    ch[3] = toPWM(yaw_rc);

    // ARM
    ch[4] = arm ? 1811 : 172;

    // AUX
    auto aux = [&](double v) {
        v = clamp(v, -1.0, 1.0);
        return (uint16_t)(172 + (v + 1.0) * 820);
    };

    ch[5] = aux(ch5);
    ch[6] = aux(ch6);
    ch[7] = aux(ch7);

    return ch;
}
  

vector<uint8_t> packChannels(const vector<uint16_t> &ch) {
    vector<uint8_t> payload(22, 0);
    int bitIndex = 0;
    for(int i = 0; i < 16; i++) {
        for(int b = 0; b < 11; b++) {
            if(ch[i] & (1 << b)) payload[bitIndex / 8] |= (1 << (bitIndex % 8));
            bitIndex++;
        }
    }
    return payload;
}

uint8_t crc8(const vector<uint8_t> &data) {
    uint8_t crc = 0;
    for(uint8_t b : data) {
        crc ^= b;
        for(int i = 0; i < 8; i++) crc = (crc & 0x80) ? (crc << 1) ^ 0xD5 : (crc << 1);
    }
    return crc;
}

vector<uint8_t> buildCRSF(const vector<uint16_t> &channels) {
    vector<uint8_t> packet = {0xC8, 24, 0x16}; // Addr, Len, Type
    vector<uint8_t> payload = packChannels(channels);
    packet.insert(packet.end(), payload.begin(), payload.end());
    
    vector<uint8_t> crcData = {0x16};
    crcData.insert(crcData.end(), payload.begin(), payload.end());
    packet.push_back(crc8(crcData));
    return packet;
}
