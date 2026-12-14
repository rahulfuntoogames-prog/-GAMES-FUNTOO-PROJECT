#include <Arduino.h>
#include <SoftwareSerial.h>
#include <string.h>
#include <stdlib.h>

// USB-TTL: USART1
// RX = PA10, TX = PA9
HardwareSerial TTL(PA10, PA9);

// ---------- Settings ----------
#define PRINTER_TX_PIN  PD0     // D0 (U8 pin 1)  -> RS232 module TXD
#define PRINTER_RX_PIN  PD8     // D8 (U11 pin 1) -> RS232 module RXD (optional)
#define PRINTER_BAUD    9600    // printer self-test slip se baud check karo

// Agar direction ulta nikle to bas dono pins swap kar do:
// #define PRINTER_TX_PIN  PD8
// #define PRINTER_RX_PIN  PD0
// ------------------------------

// SoftwareSerial(RX, TX)
SoftwareSerial Printer(PRINTER_RX_PIN, PRINTER_TX_PIN);

char inputBuffer[60];
byte inputIndex = 0;

// ---------- ESC/POS helpers ----------
void printerInit()
{
  Printer.write(0x1B); Printer.write('@');          // initialize
}

void printerAlign(byte a)                            // 0 left, 1 center, 2 right
{
  Printer.write(0x1B); Printer.write('a'); Printer.write(a);
}

void printerBold(bool on)
{
  Printer.write(0x1B); Printer.write('E'); Printer.write(on ? 1 : 0);
}

void printerSize(byte w, byte h)                     // 1 se 8
{
  byte n = ((w - 1) << 4) | (h - 1);
  Printer.write(0x1D); Printer.write('!'); Printer.write(n);
}

void printerFeed(byte lines)
{
  Printer.write(0x1B); Printer.write('d'); Printer.write(lines);
}

void printerCut()                                    // sirf cutter wale printer par
{
  Printer.write(0x1D); Printer.write('V'); Printer.write(66); Printer.write((byte)0);
}

void printerLine(const char *text)
{
  Printer.print(text);
  Printer.write('\n');
}
// -------------------------------------

void printTestSlip()
{
  printerInit();

  printerAlign(1);
  printerBold(true);
  printerSize(2, 2);
  printerLine("STM32 PRINTER");
  printerSize(1, 1);
  printerBold(false);
  printerLine("SOFTWARE SERIAL TEST OK");

  printerAlign(0);
  printerLine("--------------------------------");
  printerLine("Line 1: Hello World");
  printerLine("Line 2: STM32H7A3ZIT6");
  printerLine("TX = D0 (PD0)");
  printerLine("--------------------------------");

  printerFeed(4);
}

void processCommand(char *cmd)
{
  if (strcmp(cmd, "TEST") == 0)
  {
    printTestSlip();
    TTL.println("Test slip sent");
  }
  else if (strncmp(cmd, "PRINT ", 6) == 0)
  {
    printerLine(cmd + 6);
    printerFeed(2);
    TTL.println("Text sent");
  }
  else if (strncmp(cmd, "FEED ", 5) == 0)
  {
    printerFeed(atoi(cmd + 5));
    TTL.println("Feed sent");
  }
  else if (strcmp(cmd, "CUT") == 0)
  {
    printerCut();
    TTL.println("Cut sent");
  }
  else if (strcmp(cmd, "INIT") == 0)
  {
    printerInit();
    TTL.println("Printer initialized");
  }
  else if (strcmp(cmd, "PINTEST") == 0)
  {
    // TX pin toggle: multimeter ya LED se check karo
    Printer.end();
    pinMode(PRINTER_TX_PIN, OUTPUT);
    for (byte i = 0; i < 5; i++)
    {
      digitalWrite(PRINTER_TX_PIN, HIGH);
      delay(500);
      digitalWrite(PRINTER_TX_PIN, LOW);
      delay(500);
    }
    Printer.begin(PRINTER_BAUD);
    TTL.println("Pin test done");
  }
  else
  {
    TTL.println("Invalid command");
  }
}

void setup()
{
  TTL.begin(9600);
  Printer.begin(PRINTER_BAUD);

  delay(1000);
  printerInit();

  TTL.println();
  TTL.println("STM32H7A3ZIT6 - THERMAL PRINTER (SoftwareSerial)");
  TTL.println("--------------------------------");
  TTL.println("TEST");
  TTL.println("PRINT hello world");
  TTL.println("FEED 3");
  TTL.println("CUT");
  TTL.println("INIT");
  TTL.println("PINTEST   (TX pin 5 baar ON/OFF)");
  TTL.println("--------------------------------");
}

void loop()
{
  while (TTL.available())
  {
    char c = TTL.read();

    if (c == '\n' || c == '\r')
    {
      if (inputIndex > 0)
      {
        inputBuffer[inputIndex] = '\0';
        processCommand(inputBuffer);
        inputIndex = 0;
      }
    }
    else if (inputIndex < sizeof(inputBuffer) - 1)
    {
      inputBuffer[inputIndex++] = c;
    }
  }
}
