#include <iostream>
#include "crsf.h"


#include <random>
#include <ctime>

using namespace std;

Twist randomTwist(double vmax)
{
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

int main()
{
    
    int serialStatus = initSerial("/dev/ttyUSB0");  //imposta la porta seriale corretta per 
    // il tuo sistema, ad esempio "/dev/ttyUSB0" o "/dev/ttyACM0" su Linux,
    //  o "COM3" su Windows e la velocità di baud sara automaticamente impostata a 
    // 420000 per CRSF
    const double vmax = 27.0; // velocità massima per la mappatura throttle m/s


    if(serialStatus != 0){
        cout << "Errore apertura seriale\n";
        return 1;
    }



    while(true){
    // legge da JSON linear e angular.z
    //Twist t = readTwist("../twist.json");

    //Twinst generati a caso per test
    Twist t = randomTwist(vmax);


    // chiedi ARM
    bool arm;
    cout << "Filter? (1=arm, 0=disarm): ";
    cin >> arm;
    // genera canali e pacchetto CRSF
    vector<uint16_t> channels = twistToChannels(t, true, arm);
    vector<uint8_t> packet    = buildCRSF(channels);
    sendPacket(packet);
    // stampa il pacchetto in esadecimale

    cout << endl << "CRSF packet:\n";
    for(uint8_t b : packet)
        printf("%02X ", b);
    cout << endl;

    
    usleep(4000);

    }
    return 0;
}