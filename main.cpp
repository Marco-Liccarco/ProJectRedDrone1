#include <iostream>
#include "crsf.h"

using namespace std;

int main()
{
    // legge da JSON linear e angular.z
    Twist t = readTwist("twist.json");

    // chiedi valori per angular.x e angular.y
    cout << "Inserisci angular X (-1..1): ";
    cin >> t.angular[0];

    cout << "Inserisci angular Y (-1..1): ";
    cin >> t.angular[1];

    // chiedi ARM
    bool arm;
    cout << "Arm drone? (1=arm, 0=disarm): ";
    cin >> arm;

    // genera canali e pacchetto CRSF
    vector<uint16_t> channels = twistToChannels(t, arm);
    vector<uint8_t> packet    = buildCRSF(channels);

    // stampa il pacchetto in esadecimale
    cout << "CRSF packet:\n";
    for(uint8_t b : packet)
        printf("%02X ", b);
    cout << endl;

    return 0;
}