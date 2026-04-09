#include <SoftwareSerial.h>

SoftwareSerial SoftSerial(2, 3);

unsigned char buffer[64];   // buffer array for data received over serial port + stores incoming RFID data
int count = 0;              // counter for buffer array + tracks number of bytes received

void setup()
{
    SoftSerial.begin(9600);   // RFID reader baud rate
    Serial.begin(9600);       // Serial Monitor baud rate
}

void loop()
{
    // checks if data is available from RFID reader
    if (SoftSerial.available())
    {
        while (SoftSerial.available())
        {
            buffer[count++] = SoftSerial.read();
            if (count == 64) break; //prevents buffer overflow
        }

        // converts buffer data into a readable tag string
        String tag = "";
        for (int i = 0; i < count; i++)
        {
            if (buffer[i] >= 32 && buffer[i] <= 126)   // keep printable characters only
            {
                tag += (char)buffer[i];
            }
        }

        // Matches RFID tags to component names
        if (tag == "010024520770")
        {
            Serial.println("Component A");
        }
        else if (tag == "350079F3A817")
        {
            Serial.println("Component B");
        }
        else if (tag == "55000A969D54")
        {
            Serial.println("Component C");
        }
        else if (tag == "01002413B284")
        {
            Serial.println("Component D");
        }
        else
        {
            Serial.print("Unknown tag: ");
            Serial.println(tag);
        }

        clearBufferArray();
        count = 0;
    }

    if (Serial.available())
    {
        SoftSerial.write(Serial.read());
    }
}

//function to clear contents of the buffer
void clearBufferArray()
{
    for (int i = 0; i < count; i++)
    {
        buffer[i] = NULL;
    }
}