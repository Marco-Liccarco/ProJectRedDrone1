#include <iostream>
#include <vector>
#include <random>
#include <ctime>
#include <unistd.h> // Per usleep
#include "crsf.h"

using namespace std;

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

int main() {
    // Inizializza la seriale nativa a 420000 baud
    // Su RPi 5, /dev/ttyAMA10 usa GPIO 8 (TX) e 9 (RX)
    int serialStatus = initSerial("/dev/ttyAMA0");
    
    const double vmax = 27.0; 

    if(serialStatus != 0) {
        // L'errore dettagliato viene già stampato da initSerial in crsf.cpp
        return 1;
    }

    cout << "Seriale aperta correttamente a 420000 baud.\n";

    while(true) {
        // Per il test usiamo valori casuali
        Twist t = randomTwist(vmax);
        
                // Stampa i valori generati
        printf("\n--- INVIO DATI TWIST ---\n");
        printf("Linear:  X: %6.2f | Y: %6.2f | Z: %6.2f\n", t.linear[0], t.linear[1], t.linear[2]);
        printf("Angular: Z: %6.2f\n", t.angular[2]);
        printf("------------------------\n");

        // Chiedi lo stato di ARM (attenzione: cin blocca il loop)
       /* bool arm_input;
        cout << "Inviare pacchetto? (1=Arm, 0=Disarm): ";
        if (!(cin >> arm_input)) break;*/

        // Genera i 16 canali CRSF (mappati dai valori Twist)
        // Usiamo arm_input per il canale AUX1 (CH5)
        vector<uint16_t> channels = twistToChannels(t, true);

        // Costruisce il pacchetto binario con Header, Payload e CRC
        vector<uint8_t> packet = buildCRSF(channels);

        // Invia il pacchetto sulla seriale /dev/ttyAMA10
        if (sendPacket(packet)) {
            cout << "Pacchetto inviato! HEX: ";
            for(uint8_t b : packet) printf("%02X ", b);
            cout << endl;
        }

        // Piccolo delay per non saturare la CPU (4ms = 250Hz)
        usleep(400000);
    }

    return 0;
}
