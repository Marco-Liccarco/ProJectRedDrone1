#include <iostream>
#include <vector>
#include <random>
#include <ctime>
#include <unistd.h> // Per usleep
#include "crsf.h"
// aux 1 e 5 
using namespace std;
const int maximum =30;
bool flag = false;
// Funzione per generare Twist casuali per il test
Twist randomTwist(double vmax) {
    static std::default_random_engine eng(time(NULL));
    std::uniform_real_distribution<double> vel(-vmax, vmax);
    std::uniform_real_distribution<double> yaw(-1.0, 1.0);

    Twist t;
    t.linear[0] = vel(eng);   // vx
    t.linear[1] = vel(eng);   // vy
    t.linear[2] = vel(eng);   // vz
    t.angular[0] = 0;
    t.angular[1] = 0;
    t.angular[2] = yaw(eng);  // yaw rate
    return t;
}

Twist linearTwist(double prev) {
    
    if((prev>maximum || flag) && prev > -maximum) {prev -= 0.01;flag = true;}
    else {prev += 0.01; flag = false;}
    
    Twist t;
    t.linear[0] =  prev  ;// vx
    t.linear[1] =   0 ;// vy
    t.linear[2] =   0 ;// vz
    t.angular[0] = 0;
    t.angular[1] = 0;
    t.angular[2] = 0; // yaw rate
    return t;
}

Twist generateCircleTwist(double tom ,double height, double r, double dt)
{
    Twist tw{};

    // -----------------------
    // PARAMETRI
    // -----------------------
    const double vz_up = 1.0;     // velocità salita
    const double kz = 1.0;        // controllo quota
    const double omega = 0.5;     // rad/s (velocità rotazione)

    static double z_est = 0.0;    // stima quota (semplificata)


    // -----------------------
    // FASE 1: DECOLLO
    // -----------------------
    if (z_est < height)
    {
        tw.linear[0] = 0;
        tw.linear[1] = 0;
        tw.linear[2] = vz_up;
    }
    else
    {
        // -----------------------
        // FASE 2: CERCHIO
        // -----------------------

        double vx = -r * omega * sin(omega * tom);
        double vy =  r * omega * cos(omega * tom);

        tw.linear[0] = vx;
        tw.linear[1] = vy;

        // controllo quota (semplice P)
        double err_z = height - z_est;
        tw.linear[2] = kz * err_z;
    }

    // -----------------------
    // YAW (opzionale: guarda tangente)
    // -----------------------
    tw.angular[2] = omega;

    // -----------------------
    // aggiorna stima quota
    // -----------------------
    z_est += tw.linear[2] * dt;

    return tw;
}

int main() {
    // Inizializza la seriale nativa a 420000 baud
    // Su RPi 5, /dev/ttyAMA0 usa GPIO 8 (TX) e 9 (RX)
    int serialStatus = initSerial("/dev/ttyAMA0");
    
    const double vmax = 27.0; 
    const double angle_rate_max = 1.0;
    const double fq = 100; //frewuenza alla quale va eseguito il codice in Hz
    
    
    if(serialStatus != 0) {
        // L'errore dettagliato viene già stampato da initSerial in crsf.cpp
        return 1;
    }

    cout << "Seriale aperta correttamente a 420000 baud.\n";
    
    double tim = 0;
    
    while(true) {
        
        // legge da JSON linear e angular.z
        //Twist t = readTwist("../twist.json");
        
        // Per il test usiamo valori casuali
        Twist t = generateCircleTwist(tim, 2, 3, 1/fq);
        tim += 1/fq;
        // Per il test usiamo valori casuali
        //Twist t = randomTwist(vmax);
        
        // Stampa i valori generati
        printf("\n--- INVIO DATI TWIST ---\n");
        printf("Linear:  X: %6.2f | Y: %6.2f | Z: %6.2f\n", t.linear[0], t.linear[1], t.linear[2]);
        printf("Angular: Z: %6.2f\n", t.angular[2]);
        printf("------------------------\n");

        // Genera i 16 canali CRSF (mappati dai valori Twist)
        // in ordine twist to channels ha:
        //twist, velocità max del drone al 100%, rateo di cambiamento inclinazione del drone al secondo, attuale orientamento yaw del drone preso da ros, frequenza di esecuzione codice perscalare il max incremento di variabili, armamento, 3 canali ausiliari
        vector<uint16_t> channels = twistToChannels(t , vmax , angle_rate_max , 0 , 1/fq , true, 0, 0, 0);

        // Costruisce il pacchetto binario con Header, Payload e CRC
        vector<uint8_t> packet = buildCRSF(channels);

        // Invia il pacchetto sulla seriale /dev/ttyAMA0
        if (sendPacket(packet)) {
            cout << "Pacchetto inviato! HEX: ";
            for(uint8_t b : packet) printf("%02X ", b);
            cout << endl;
        }
        
        
        // Piccolo delay per non saturare la CPU (4ms = 250Hz)
        usleep(1/fq*1000000);
    }

    return 0;
}
