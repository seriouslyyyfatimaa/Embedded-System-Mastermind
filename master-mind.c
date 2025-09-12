/*
 * MasterMind implementation: template; see comments below on which parts need to be completed
 * CW spec: https://www.macs.hw.ac.uk/~hwloidl/Courses/F28HS/F28HS_CW2_2022.pdf
 * This repo: https://gitlab-student.macs.hw.ac.uk/f28hs-2021-22/f28hs-2021-22-staff/f28hs-2021-22-cwk2-sys

 * Compile: 
 gcc -c -o lcdBinary.o lcdBinary.c
 gcc -c -o master-mind.o master-mind.c
 gcc -o master-mind master-mind.o lcdBinary.o
 * Run:     
 sudo ./master-mind

 OR use the Makefile to build
 > make all
 and run
 > make run
 and test
 > make test

 ***********************************************************************
 * The Low-level interface to LED, button, and LCD is based on:
 * wiringPi libraries by
 * Copyright (c) 2012-2013 Gordon Henderson.
 ***********************************************************************
 * See:
 *	https://projects.drogon.net/raspberry-pi/wiringpi/
 *
 *    wiringPi is free software: you can redistribute it and/or modify
 *    it under the terms of the GNU Lesser General Public License as published by
 *    the Free Software Foundation, either version 3 of the License, or
 *    (at your option) any later version.
 *
 *    wiringPi is distributed in the hope that it will be useful,
 *    but WITHOUT ANY WARRANTY; without even the implied warranty of
 *    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *    GNU Lesser General Public License for more details.
 *
 *    You should have received a copy of the GNU Lesser General Public License
 *    along with wiringPi.  If not, see <http://www.gnu.org/licenses/>.
 ***********************************************************************
*/

/* ======================================================= */
/* SECTION: includes                                       */
/* ------------------------------------------------------- */

#include <stdio.h>      
#include <stdlib.h>     
#include <stdint.h>     
#include <stdarg.h>     

#include <unistd.h>     
#include <string.h>     
#include <time.h>       

#include <errno.h>      
#include <fcntl.h>      
#include <pthread.h>    
#include <sys/time.h>   
#include <sys/mman.h>   
#include <sys/stat.h>   
#include <sys/wait.h>   
#include <sys/ioctl.h>  

/* --------------------------------------------------------------------------- */
/* Config settings */
/* you can use CPP flags to e.g. print extra debugging messages */
/* or switch between different versions of the code e.g. digitalWrite() in Assembler */
#define DEBUG       // Define DEBUG flag for debugging messages
#undef ASM_CODE    // Undefine ASM_CODE flag (not using assembly code)

// =======================================================
// Tunables
// PINs (based on BCM numbering)
// For wiring see CW spec: https://www.macs.hw.ac.uk/~hwloidl/Courses/F28HS/F28HS_CW2_2022.pdf
#define LED 26      // GPIO pin for green LED
#define LED2 5      // GPIO pin for red LED
#define BUTTON 19   // GPIO pin for button
// =======================================================
// delay for loop iterations (mainly), in ms
#define DELAY 200   // 0.2s delay in milliseconds
#define TIMEOUT 3000000 // 3s timeout in microseconds
// =======================================================
// APP constants   ---------------------------------
#define COLS 3      // Number of colors
#define SEQL 3      // Length of the sequence
// =======================================================

// generic constants
#ifndef TRUE
#define TRUE (1 == 1)   // Define TRUE as 1
#define FALSE (1 == 2)  // Define FALSE as 0
#endif

#define PAGE_SIZE (4 * 1024)    // Page size for memory mapping
#define BLOCK_SIZE (4 * 1024)   // Block size for memory mapping

#define INPUT 0     // Input mode for GPIO
#define OUTPUT 1    // Output mode for GPIO

#define LOW 0       // Low voltage level
#define HIGH 1      // High voltage level

// =======================================================
// Wiring (see inlined initialisation routine)
#define STRB_PIN 24     // Strobe pin for LCD
#define RS_PIN 25       // Register select pin for LCD
#define DATA0_PIN 23    // Data pin 0 for LCD
#define DATA1_PIN 10    // Data pin 1 for LCD
#define DATA2_PIN 27    // Data pin 2 for LCD
#define DATA3_PIN 22    // Data pin 3 for LCD

/* ======================================================= */
/* SECTION: constants and prototypes                       */
/* ------------------------------------------------------- */

// =======================================================
// char data for the CGRAM, i.e. defining new characters for the display
static unsigned char newChar[8] =  // Custom character definition for LCD
    {
        0b11111,
        0b10001,
        0b10001,
        0b10101,
        0b11111,
        0b10001,
        0b10001,
        0b11111,
};

/* Constants */
static const int colors = COLS;     // Number of colors
static const int seqlen = SEQL;     // Length of sequence

static char *color_names[] = {"red", "green", "blue"};  // Color names array

static int *theSeq = NULL;  // Pointer to store the secret sequence

static int *seq1, *seq2, *cpy1, *cpy2;  // Sequence pointers for matching

/* --------------------------------------------------------------------------- */

// data structure holding data on the representation of the LCD
struct lcdDataStruct
{
  int bits, rows, cols;     // LCD configuration
  int rsPin, strbPin;       // LCD control pins
  int dataPins[8];          // LCD data pins
  int cx, cy;               // Current cursor position
};

static int lcdControl;      // LCD control variable

/* ***************************************************************************** */
/* INLINED fcts from wiringPi/devLib/lcd.c: */
// HD44780U Commands (see Fig 11, p28 of the Hitachi HD44780U datasheet)
#define LCD_CLEAR 0x01      
#define LCD_HOME 0x02       
#define LCD_ENTRY 0x04      
#define LCD_CTRL 0x08       
#define LCD_CDSHIFT 0x10    
#define LCD_FUNC 0x20       
#define LCD_CGRAM 0x40      
#define LCD_DGRAM 0x80      

// Bits in the entry register
#define LCD_ENTRY_SH 0x01   // Shift enable bit
#define LCD_ENTRY_ID 0x02   // Increment/decrement bit

// Bits in the control register
#define LCD_BLINK_CTRL 0x01 // Blink control bit
#define LCD_CURSOR_CTRL 0x02 // Cursor control bit
#define LCD_DISPLAY_CTRL 0x04 // Display control bit

// Bits in the function register
#define LCD_FUNC_F 0x04     // Font bit
#define LCD_FUNC_N 0x08     // Number of lines bit
#define LCD_FUNC_DL 0x10    // Data length bit

#define LCD_CDSHIFT_RL 0x04 // Right/left shift direction

// Mask for the bottom 64 pins which belong to the Raspberry Pi
#define PI_GPIO_MASK (0xFFFFFFC0)

static unsigned int gpiobase;   // Base address for GPIO
static uint32_t *gpio;          // Pointer to GPIO memory

static int timed_out = 0;       // Timeout flag

/* ------------------------------------------------------- */
// misc prototypes
int failure(int fatal, const char *message, ...);  // Error handling function
void waitForEnter(void);                           // Wait for enter key press
int waitForButton(uint32_t *gpio, int button);     // Wait for button press

/* ======================================================= */
/* SECTION: hardware interface (LED, button, LCD display)  */
/* ------------------------------------------------------- */
/* low-level interface to the hardware */
/* COMPLETE the code for all of the functions in this SECTION */
/* Either put them in a separate file, lcdBinary.c, and use   */
/* inline Assembler there, or use a standalone Assembler file */
/* You can also directly implement them here (inline Asm).    */
/* ********************************************************** */

/* These are just prototypes; you need to complete the code for each function */

/* send a @value@ (LOW or HIGH) on pin number @pin@; @gpio@ is the mmaped GPIO base address */
void digitalWrite(uint32_t *gpio, int pin, int value)
{
  int pin_offset = pin % 32;            // Calculate pin offset within register
  uint32_t pin_mask = 1 << pin_offset;  // Create pin mask

  uint32_t *gpio_register = gpio + (pin / 32);  // Calculate GPIO register address

  if (value)
  {
    // Set pin using assembly
    asm volatile("str %1, [%0, #0x1C]" : : "r"(gpio_register), "r"(pin_mask));
  }
  else
  {
    // Clear pin using assembly
    asm volatile("str %1, [%0, #0x28]" : : "r"(gpio_register), "r"(pin_mask));
  }
}

/* set the @mode@ of a GPIO @pin@ to INPUT or OUTPUT; @gpio@ is the mmaped GPIO base address */
void pinMode(uint32_t *gpio, int pin, int mode)
{
  uint32_t reg = *(gpio + (pin / 10));  // Get current register value
  int offset = (pin % 10) * 3;          // Calculate bit offset
  uint32_t mask = 7 << offset;          // Create mask for pin mode bits

  // Clear mode bits using assembly
  asm volatile(
      "bic %[reg], %[mask]"
      : [reg] "+r"(reg)
      : [mask] "r"(mask));

  // Set new mode using assembly
  asm volatile(
      "orr %[reg], %[mode]"
      : [reg] "+r"(reg)
      : [mode] "r"(mode << offset));

  *(gpio + (pin / 10)) = reg;  // Write back to register
}

/* send a @value@ (LOW or HIGH) on pin number @pin@; @gpio@ is the mmaped GPIO base address */
void writeLED(uint32_t *gpio, int led, int value)
{
  pinMode(gpio, led, 1);        // Set LED pin as output
  digitalWrite(gpio, led, value); // Write value to LED
}

/* read a @value@ (LOW or HIGH) from pin number @pin@ (a button device); @gpio@ is the mmaped GPIO base address */
int readButton(uint32_t *gpio, int button)
{
  uint32_t *gpio_register = gpio + (button / 10);  // Calculate GPIO register
  int pin_offset = (button % 10) * 3;              // Calculate pin offset

  // Set pin as input
  pinMode(gpio, button, 0);

  // Read pin state using assembly
  int result;
  asm volatile(
      "ldr r0, [%1, #52] \n"   // Load GPIO level register
      "mov r1, #1 \n"          // Create mask
      "lsl r1, r1, %2 \n"      // Shift mask to pin position
      "and r0, r0, r1 \n"      // Mask the pin bit
      "mov %0, r0 \n"          // Store result
      : "=r"(result)           // Output operand
      : "r"(gpio), "r"(button) // Input operands
      : "r0", "r1"             // Clobbered registers
  );

  return (result != 0);  // Return button state
}

/* wait for a button input on pin number @button@; @gpio@ is the mmaped GPIO base address */
int waitForButton(uint32_t *gpio, int button)
{
    struct timespec start, current;  // Time tracking variables
    clock_gettime(CLOCK_MONOTONIC, &start);  // Get start time
    
    // Wait for button press with timeout
    while (1) {
        if (readButton(gpio, button)) {  // Check button state
            // Wait for debounce
            delay(60);
            if (readButton(gpio, button)) {  // Confirm button press
                return 1;
            }
        }
        
        // Check timeout
        clock_gettime(CLOCK_MONOTONIC, &current);  // Get current time
        if ((current.tv_sec - start.tv_sec) > 5) { // 5 second timeout
            return 0;
        }
        
        delay(20); // Small delay to prevent CPU hogging
    }
}

/* ======================================================= */
/* SECTION: game logic                                     */
/* ------------------------------------------------------- */
/* AUX fcts of the game logic */

/* ********************************************************** */
/* COMPLETE the code for all of the functions in this SECTION */
/* Implement these as C functions in this file                */
/* ********************************************************** */

/* initialise the secret sequence; by default it should be a random sequence */
void initSeq()
{
  if (theSeq == NULL)  // Check if sequence is not initialized
  {
    theSeq = (int *)malloc(SEQL * sizeof(int));  // Allocate memory
    if (theSeq == NULL)  // Check allocation success
    {
      fprintf(stderr, "Memory allocation for the Sequence failed \n");
      exit(EXIT_FAILURE);
    }
  }

  srand(time(NULL));  // Seed random number generator

  for (int i = 0; i < SEQL; i++)  // Generate random sequence
  {
    theSeq[i] = rand() % COLS + 1;  // Random number between 1 and COLS
  }
}

/* display the sequence on the terminal window, using the format from the sample run in the spec */
void showSeq(int *seq)
{
  printf("Secret: ");  // Print prefix
  for (int i = 0; i < SEQL; i++)  // Loop through sequence
  {
    printf("%d ", seq[i]);  // Print each number
  }
  printf("\n");  // New line
}

#define NAN1 8  // Not a number value 1
#define NAN2 9  // Not a number value 2

/* counts how many entries in seq2 match entries in seq1 */
/* returns exact and approximate matches, encoded in a single value */
int countMatches(int *seq1, int *seq2)
{
  int exactMatches = 0;      // Count of exact matches
  int approximateMatches = 0; // Count of approximate matches

  int seq1Matched[SEQL] = {0};  // Track matched positions in seq1
  int seq2Matched[SEQL] = {0};  // Track matched positions in seq2

  // Count exact matches
  for (int i = 0; i < SEQL; i++)
  {
    if (seq1[i] == seq2[i])  // Check for exact match
    {
      exactMatches++;
      seq1Matched[i] = 1;  // Mark as matched
      seq2Matched[i] = 1;
    }
  }

  // Count approximate matches
  for (int i = 0; i < SEQL; i++)
  {
    if (!seq1Matched[i])  // Only check unmatched positions
    {
      for (int j = 0; j < SEQL; j++)
      {
        if (!seq2Matched[j] && seq1[i] == seq2[j])  // Check for value match
        {
          approximateMatches++;
          seq1Matched[i] = 1;  // Mark as matched
          seq2Matched[j] = 1;
          break;
        }
      }
    }
  }

  return exactMatches * 10 + approximateMatches;  // Encode matches in single value
}

/* show the results from calling countMatches on seq1 and seq1 */
void showMatches(int code, int *seq1, int *seq2, int lcd_format)
{
  /* Assuming the sequences are inputted */
  // int encodedMatches = countMatches(seq1, seq2); // exact in tens, approximate in ones
  // int approx = encodedMatches % 10;
  // int exact = (encodedMatches - approx) / 10;

  /* Assuming code is the output of countMatches */
  int approx = code % 10;      // Extract approximate matches
  int exact = (code - approx) / 10;  // Extract exact matches

  printf("%d exact\n", exact);      // Print exact matches
  printf("%d approximate\n", approx); // Print approximate matches
}

/* parse an integer value as a list of digits, and put them into @seq@ */
/* needed for processing command-line with options -s or -u            */
void readSeq(int *seq, int val)
{
  if (seq == NULL)  // Check if sequence is not allocated
  {
    seq = (int *)malloc(SEQL * sizeof(int));  // Allocate memory
  }

  int first = val / 100;        // Extract first digit
  int second = (val % 100) / 10; // Extract second digit
  int third = (val % 100) % 10;  // Extract third digit

  seq[0] = first;   // Store first digit
  seq[1] = second;  // Store second digit
  seq[2] = third;   // Store third digit
}

/* read a guess sequence fron stdin and store the values in arr */
/* only needed for testing the game logic, without button input */
int readNum(int max)
{
  printf("Enter %d numbers.\n", SEQL);  // Prompt for input

  int inputs[SEQL];  // Array to store inputs
  int counter = 0;    // Input counter
  int input;          // Temporary input variable
  while (counter < SEQL)  // Loop until all inputs received
  {
    scanf("%d", &input);  // Read input

    if (input > COLS || input < 1)  // Validate input range
    {
      printf("Input range is between 1 and %d. Terminating\n", COLS);
      return 1;
    }

    inputs[counter] = input;  // Store valid input
    counter++;                // Increment counter
  }
  return 0;
}

/* ======================================================= */
/* SECTION: TIMER code                                     */
/* ------------------------------------------------------- */
/* TIMER code */

/* timestamps needed to implement a time-out mechanism */
static uint64_t startT, stopT;  // Start and stop timestamps

/* ********************************************************** */
/* COMPLETE the code for all of the functions in this SECTION */
/* Implement these as C functions in this file                */
/* ********************************************************** */

uint64_t timeInMicroseconds()
{
  struct timeval currentTime;  // Time structure
  gettimeofday(&currentTime, NULL);  // Get current time
  uint64_t microseconds = (uint64_t)currentTime.tv_sec * 1000000 + (uint64_t)currentTime.tv_usec;  // Convert to microseconds

  return microseconds;
}

/* this should be the callback, triggered via an interval timer, */
/* that is set-up through a call to sigaction() in the main fct. */
void timer_handler(int signum)
{
  uint64_t time = timeInMicroseconds();  // Get current time
}

/* ======================================================= */
/* SECTION: Aux function                                   */
/* ------------------------------------------------------- */
/* misc aux functions */
int failure(int fatal, const char *message, ...)
{
  va_list argp;          // Variable argument list
  char buffer[1024];     // Buffer for message

  if (!fatal) //  && wiringPiReturnCodes)
    return -1;

  va_start(argp, message);  // Initialize variable arguments
  vsnprintf(buffer, 1023, message, argp);  // Format message
  va_end(argp);            // Clean up variable arguments

  fprintf(stderr, "%s", buffer);  // Print error message
  exit(EXIT_FAILURE);             // Exit program

  return 0;
}

/*
 * waitForEnter:
 *********************************************************************************
 */

void waitForEnter(void)
{
  printf("Press ENTER to continue: ");  // Prompt user
  (void)fgetc(stdin);                  // Wait for enter key
}

/*
 * delay:
 *	Wait for some number of milliseconds
 *********************************************************************************
 */
void delay(unsigned int howLong)
{
  struct timespec sleeper, dummy;  // Time structures

  sleeper.tv_sec = (time_t)(howLong / 1000);  // Set seconds
  sleeper.tv_nsec = (long)(howLong % 1000) * 1000000;  // Set nanoseconds

  nanosleep(&sleeper, &dummy);  // Sleep for specified time
}

/* From wiringPi code; comment by Gordon Henderson
 * delayMicroseconds:
 *	This is somewhat intersting. It seems that on the Pi, a single call
 *	to nanosleep takes some 80 to 130 microseconds anyway, so while
 *	obeying the standards (may take longer), it's not always what we
 *	want!
 *
 *	So what I'll do now is if the delay is less than 100uS we'll do it
 *	in a hard loop, watching a built-in counter on the ARM chip. This is
 *	somewhat sub-optimal in that it uses 100% CPU, something not an issue
 *	in a microcontroller, but under a multi-tasking, multi-user OS, it's
 *	wastefull, however we've no real choice )-:
 *
 *      Plan B: It seems all might not be well with that plan, so changing it
 *      to use gettimeofday () and poll on that instead...
 *********************************************************************************
 */

void delayMicroseconds(unsigned int howLong)
{
  struct timespec sleeper;      // Time structure
  unsigned int uSecs = howLong % 1000000;  // Microseconds part
  unsigned int wSecs = howLong / 1000000;  // Seconds part

  /**/ if (howLong == 0)  // Check for zero delay
    return;
#if 0
  else if (howLong  < 100)
    delayMicrosecondsHard (howLong) ;
#endif
  else
  {
    sleeper.tv_sec = wSecs;              // Set seconds
    sleeper.tv_nsec = (long)(uSecs * 1000L);  // Set nanoseconds
    nanosleep(&sleeper, NULL);           // Sleep
  }
}

/* ======================================================= */
/* SECTION: LCD functions                                  */
/* ------------------------------------------------------- */
/* medium-level interface functions (all in C) */

/* from wiringPi:
 * strobe:
 *	Toggle the strobe (Really the "E") pin to the device.
 *	According to the docs, data is latched on the falling edge.
 *********************************************************************************
 */
void strobe(const struct lcdDataStruct *lcd) 
{
  // Note timing changes for new version of delayMicroseconds ()
  digitalWrite(gpio, lcd->strbPin, 1);  // Set strobe high
  delayMicroseconds(60);                 // Wait
  digitalWrite(gpio, lcd->strbPin, 0);  // Set strobe low
  delayMicroseconds(60);                 // Wait
}

/*
 * sentDataCmd:
 *	Send an data or command byte to the display.
 *********************************************************************************
 */

void sendDataCmd(const struct lcdDataStruct *lcd, unsigned char data) 
{
  register unsigned char myData = data;  // Local copy of data
  unsigned char i, d4;                  // Loop counter and nibble

  if (lcd->bits == 4)  // 4-bit mode
  {
    d4 = (myData >> 4) & 0x0F;  // Get high nibble
    for (i = 0; i < 4; ++i)     // Send high nibble
    {
      digitalWrite(gpio, lcd->dataPins[i], (d4 & 1));  // Send bit
      d4 >>= 1;                                        // Shift to next bit
    }
    strobe(lcd);  // Strobe to latch data

    d4 = myData & 0x0F;  // Get low nibble
    for (i = 0; i < 4; ++i)  // Send low nibble
    {
      digitalWrite(gpio, lcd->dataPins[i], (d4 & 1));  // Send bit
      d4 >>= 1;                                        // Shift to next bit
    }
  }
  else  // 8-bit mode
  {
    for (i = 0; i < 8; ++i)  // Send all 8 bits
    {
      digitalWrite(gpio, lcd->dataPins[i], (myData & 1));  // Send bit
      myData >>= 1;                                        // Shift to next bit
    }
  }
  strobe(lcd);  // Strobe to latch data
}

/*
 * lcdPutCommand:
 *	Send a command byte to the display
 *********************************************************************************
 */
void lcdPutCommand(const struct lcdDataStruct *lcd, unsigned char command)
{
#ifdef DEBUG
  fprintf(stderr, "lcdPutCommand: digitalWrite(%d,%d) and sendDataCmd(%d,%d)\n", lcd->rsPin, 0, lcd, command);
#endif
  digitalWrite(gpio, lcd->rsPin, 0);  // Set to command mode
  sendDataCmd(lcd, command);          // Send command
  delay(3);                           // Short delay
}

void lcdPut4Command(const struct lcdDataStruct *lcd, unsigned char command)
{
  register unsigned char myCommand = command;  // Local copy
  register unsigned char i;                   // Loop counter

  digitalWrite(gpio, lcd->rsPin, 0);  // Set to command mode

  for (i = 0; i < 4; ++i)  // Send 4 bits
  {
    digitalWrite(gpio, lcd->dataPins[i], (myCommand & 1));  // Send bit
    myCommand >>= 1;                                        // Shift to next bit
  }
  strobe(lcd);  // Strobe to latch data
}

/*
 * lcdHome: lcdClear:
 *	Home the cursor or clear the screen.
 *********************************************************************************
 */
void lcdHome(struct lcdDataStruct *lcd)
{
#ifdef DEBUG
  fprintf(stderr, "lcdHome: lcdPutCommand(%d,%d)\n", lcd, LCD_HOME);
#endif
  lcdPutCommand(lcd, LCD_HOME);  // Send home command
  lcd->cx = lcd->cy = 0;         // Reset cursor position
  delay(6);                      // Delay for command to complete
}

void lcdClear(struct lcdDataStruct *lcd)
{
#ifdef DEBUG
  fprintf(stderr, "lcdClear: lcdPutCommand(%d,%d) and lcdPutCommand(%d,%d)\n", lcd, LCD_CLEAR, lcd, LCD_HOME);
#endif
  lcdPutCommand(lcd, LCD_CLEAR);  // Send clear command
  lcdPutCommand(lcd, LCD_HOME);   // Send home command
  lcd->cx = lcd->cy = 0;          // Reset cursor position
  delay(6);                       // Delay for command to complete
}

/*
 * lcdPosition:
 *	Update the position of the cursor on the display.
 *	Ignore invalid locations.
 *********************************************************************************
 */
void lcdPosition(struct lcdDataStruct *lcd, int x, int y)
{
  // Check for valid coordinates
  if ((x > lcd->cols) || (x < 0))
    return;
  if ((y > lcd->rows) || (y < 0))
    return;

  // Set cursor position
  lcdPutCommand(lcd, x + (LCD_DGRAM | (y > 0 ? 0x40 : 0x00) /* rowOff [y] */));

  lcd->cx = x;  // Update current x position
  lcd->cy = y;  // Update current y position
}

/*
 * lcdDisplay: lcdCursor: lcdCursorBlink:
 *	Turn the display, cursor, cursor blinking on/off
 *********************************************************************************
 */
void lcdDisplay(struct lcdDataStruct *lcd, int state)
{
  if (state)
    lcdControl |= LCD_DISPLAY_CTRL;  // Turn display on
  else
    lcdControl &= ~LCD_DISPLAY_CTRL; // Turn display off

  lcdPutCommand(lcd, LCD_CTRL | lcdControl);  // Send control command
}

void lcdCursor(struct lcdDataStruct *lcd, int state)
{
  if (state)
    lcdControl |= LCD_CURSOR_CTRL;  // Turn cursor on
  else
    lcdControl &= ~LCD_CURSOR_CTRL; // Turn cursor off

  lcdPutCommand(lcd, LCD_CTRL | lcdControl);  // Send control command
}

void lcdCursorBlink(struct lcdDataStruct *lcd, int state)
{
  if (state)
    lcdControl |= LCD_BLINK_CTRL;  // Turn blinking on
  else
    lcdControl &= ~LCD_BLINK_CTRL; // Turn blinking off

  lcdPutCommand(lcd, LCD_CTRL | lcdControl);  // Send control command
}

/*
 * lcdPutchar:
 *	Send a data byte to be displayed on the display. We implement a very
 *	simple terminal here - with line wrapping, but no scrolling. Yet.
 *********************************************************************************
 */
void lcdPutchar(struct lcdDataStruct *lcd, unsigned char data)
{
  digitalWrite(gpio, lcd->rsPin, 1);  // Set to data mode
  sendDataCmd(lcd, data);             // Send data

  // Handle cursor position and wrapping
  if (++lcd->cx == lcd->cols)  // Check for end of line
  {
    lcd->cx = 0;               // Reset to start of line
    if (++lcd->cy == lcd->rows)  // Check for last line
      lcd->cy = 0;             // Reset to first line

    // Update cursor position
    lcdPutCommand(lcd, lcd->cx + (LCD_DGRAM | (lcd->cy > 0 ? 0x40 : 0x00) /* rowOff [lcd->cy] */));
  }
}

/*
 * lcdPuts:
 *	Send a string to be displayed on the display
 *********************************************************************************
 */
void lcdPuts(struct lcdDataStruct *lcd, const char *string)
{
  while (*string)  // Loop until null terminator
    lcdPutchar(lcd, *string++);  // Send each character
}

/* ======================================================= */
/* SECTION: aux functions for game logic                   */
/* ------------------------------------------------------- */

/* ********************************************************** */
/* COMPLETE the code for all of the functions in this SECTION */
/* Implement these as C functions in this file                */
/* ********************************************************** */

/* --------------------------------------------------------------------------- */
/* interface on top of the low-level pin I/O code */

/* blink the led on pin @led@, @c@ times */
void blinkN(uint32_t *gpio, int led, int c)
{
  for (int i = 0; i < c; i++)  // Loop for count times
  {
    digitalWrite(gpio, led, HIGH);  // Turn LED on
    usleep(DELAY * 2000);          // Delay

    digitalWrite(gpio, led, LOW);   // Turn LED off
    usleep(DELAY * 2000);          // Delay
  }
}

/* ======================================================= */
/* SECTION: main fct                                       */
/* ------------------------------------------------------- */
int main(int argc, char *argv[])
{
  struct lcdDataStruct *lcd;  // LCD structure
  int bits, rows, cols;       // LCD configuration
  unsigned char func;         // LCD function

  int found = 0, attempts = 0, i, j, code;  // Game variables
  int c, d, buttonPressed, rel, foo;        // Temporary variables
  int *attSeq;                              // Attempt sequence

  int pinLED = LED, pin2LED2 = LED2, pinButton = BUTTON;  // Pin assignments
  int fSel, shift, pin, clrOff, setOff, off, res;         // GPIO variables
  int fd;                                                 // File descriptor

  int exact, contained;  // Match counts
  char str1[32];        // String buffers
  char str2[32];

  struct timeval t1, t2;  // Time variables
  int t;

  char buf[32];  // General buffer

  // variables for command-line processing
  char str_in[20], str[20] = "some text";  // Input buffers
  int verbose = 0, debug = 0, help = 0, opt_m = 0, opt_n = 0, opt_s = 0, unit_test = 0, res_matches = 0;  // Flags

  // -------------------------------------------------------
  // process command-line arguments
  // see: man 3 getopt for docu and an example of command line parsing
  {
    int opt;
    while ((opt = getopt(argc, argv, "hvdus:")) != -1)  // Parse options
    {
      switch (opt)
      {
      case 'v':  // Verbose flag
        verbose = 1;
        break;
      case 'h':  // Help flag
        help = 1;
        break;
      case 'd':  // Debug flag
        debug = 1;
        break;
      case 'u':  // Unit test flag
        unit_test = 1;
        break;
      case 's':  // Secret sequence
        opt_s = atoi(optarg);
        break;
      default: /* '?' */
        fprintf(stderr, "Usage: %s [-h] [-v] [-d] [-u <seq1> <seq2>] [-s <secret seq>]  \n", argv[0]);
        exit(EXIT_FAILURE);
      }
    }
  }

  if (help)  // Display help if requested
  {
    fprintf(stderr, "MasterMind program, running on a Raspberry Pi, with connected LED, button and LCD display\n");
    fprintf(stderr, "Use the button for input of numbers. The LCD display will show the matches with the secret sequence.\n");
    fprintf(stderr, "For full specification of the program see: https://www.macs.hw.ac.uk/~hwloidl/Courses/F28HS/F28HS_CW2_2022.pdf\n");
    fprintf(stderr, "Usage: %s [-h] [-v] [-d] [-u <seq1> <seq2>] [-s <secret seq>]  \n", argv[0]);
    exit(EXIT_SUCCESS);
  }

  if (unit_test && optind >= argc - 1)  // Check unit test arguments
  {
    fprintf(stderr, "Expected 2 arguments after option -u\n");
    exit(EXIT_FAILURE);
  }

  if (verbose && unit_test)  // Debug output for unit test
  {
    printf("1st argument = %s\n", argv[optind]);
    printf("2nd argument = %s\n", argv[optind + 1]);
  }

  if (verbose)  // Display settings if verbose
  {
    fprintf(stdout, "Settings for running the program\n");
    fprintf(stdout, "Verbose is %s\n", (verbose ? "ON" : "OFF"));
    fprintf(stdout, "Debug is %s\n", (debug ? "ON" : "OFF"));
    fprintf(stdout, "Unittest is %s\n", (unit_test ? "ON" : "OFF"));
    if (opt_s)
      fprintf(stdout, "Secret sequence set to %d\n", opt_s);
  }

  // Allocate memory for sequences
  seq1 = (int *)malloc(seqlen * sizeof(int));
  seq2 = (int *)malloc(seqlen * sizeof(int));
  cpy1 = (int *)malloc(seqlen * sizeof(int));
  cpy2 = (int *)malloc(seqlen * sizeof(int));

  // check for -u option, and if so run a unit test on the matching function
  if (unit_test && argc > optind + 1)
  { // more arguments to process; only needed with -u
    strcpy(str_in, argv[optind]);  // Copy first sequence
    opt_m = atoi(str_in);          // Convert to integer
    strcpy(str_in, argv[optind + 1]);  // Copy second sequence
    opt_n = atoi(str_in);              // Convert to integer
    
    // Test matches function
    readSeq(seq1, opt_m);  // Parse first sequence
    readSeq(seq2, opt_n);  // Parse second sequence
    if (verbose)
      fprintf(stdout, "Testing matches function with sequences %d and %d\n", opt_m, opt_n);
    res_matches = countMatches(seq1, seq2);  // Count matches
    showMatches(res_matches, seq1, seq2, 1); // Show results
    exit(EXIT_SUCCESS);                      // Exit after test
  }

  if (opt_s)  // If secret sequence provided
  { 
    if (theSeq == NULL)
      theSeq = (int *)malloc(seqlen * sizeof(int));  // Allocate memory
    readSeq(theSeq, opt_s);  // Read secret sequence
    if (verbose)
    {
      fprintf(stderr, "Running program with secret sequence:\n");
      showSeq(theSeq);  // Show secret sequence
    }
  }

  // -------------------------------------------------------
  // LCD constants, hard-coded: 16x2 display, using a 4-bit connection
  bits = 4;    // 4-bit mode
  cols = 16;   // 16 columns
  rows = 2;    // 2 rows
  // -------------------------------------------------------

  printf("Raspberry Pi LCD driver, for a %dx%d display (%d-bit wiring) \n", cols, rows, bits);

  if (geteuid() != 0)  // Check for root privileges
    fprintf(stderr, "setup: Must be root. (Did you forget sudo?)\n");

  // init of guess sequence, and copies (for use in countMatches)
  attSeq = (int *)malloc(seqlen * sizeof(int));  // Allocate attempt sequence
  cpy1 = (int *)malloc(seqlen * sizeof(int));    // Allocate copy 1
  cpy2 = (int *)malloc(seqlen * sizeof(int));    // Allocate copy 2

  // -----------------------------------------------------------------------------
  // constants for RPi3
  gpiobase = 0x3F200000;  // GPIO base address

  // -----------------------------------------------------------------------------
  // memory mapping
  // Open the master /dev/memory device
  if ((fd = open("/dev/mem", O_RDWR | O_SYNC | O_CLOEXEC)) < 0)
    return failure(FALSE, "setup: Unable to open /dev/mem: %s\n", strerror(errno));

  // GPIO:
  gpio = (uint32_t *)mmap(0, BLOCK_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, gpiobase);
  if ((int32_t)gpio == -1)
    return failure(FALSE, "setup: mmap (GPIO) failed: %s\n", strerror(errno));

  // -------------------------------------------------------
  // Configuration of LED, BUTTON and LCD pins
  pinMode(gpio, pinLED, OUTPUT);      // Set LED as output
  pinMode(gpio, pin2LED2, OUTPUT);    // Set second LED as output
  pinMode(gpio, pinButton, INPUT);    // Set button as input
  pinMode(gpio, STRB_PIN, OUTPUT);    // Set strobe pin as output
  pinMode(gpio, RS_PIN, OUTPUT);      // Set RS pin as output
  pinMode(gpio, DATA0_PIN, OUTPUT);   // Set data pins as outputs
  pinMode(gpio, DATA1_PIN, OUTPUT);
  pinMode(gpio, DATA2_PIN, OUTPUT);
  pinMode(gpio, DATA3_PIN, OUTPUT);

  // -------------------------------------------------------
  // INLINED version of lcdInit (can only deal with one LCD attached to the RPi):
  // Create a new LCD:
  lcd = (struct lcdDataStruct *)malloc(sizeof(struct lcdDataStruct));
  if (lcd == NULL)
    return -1;

  // hard-wired GPIO pins
  lcd->rsPin = RS_PIN;        // Set RS pin
  lcd->strbPin = STRB_PIN;    // Set strobe pin
  lcd->bits = 4;              // 4-bit mode
  lcd->rows = rows;           // Number of rows
  lcd->cols = cols;           // Number of columns
  lcd->cx = 0;                // Initial cursor x
  lcd->cy = 0;                // Initial cursor y

  lcd->dataPins[0] = DATA0_PIN;  // Set data pins
  lcd->dataPins[1] = DATA1_PIN;
  lcd->dataPins[2] = DATA2_PIN;
  lcd->dataPins[3] = DATA3_PIN;

  digitalWrite(gpio, lcd->rsPin, 0);  // Initialize RS pin
  pinMode(gpio, lcd->rsPin, OUTPUT);   // Set RS pin as output
  digitalWrite(gpio, lcd->strbPin, 0); // Initialize strobe pin
  pinMode(gpio, lcd->strbPin, OUTPUT); // Set strobe pin as output

  for (i = 0; i < bits; ++i)  // Initialize data pins
  {
    digitalWrite(gpio, lcd->dataPins[i], 0);  // Set pin low
    pinMode(gpio, lcd->dataPins[i], OUTPUT);  // Set as output
  }
  delay(35); // mS

  // Gordon Henderson's explanation of this part of the init code (from wiringPi):
// 4-bit mode?
//	OK. This is a PIG and it's not at all obvious from the documentation I had,
//	so I guess some others have worked through either with better documentation
//	or more trial and error... Anyway here goes:
//
//	It seems that the controller needs to see the FUNC command at least 3 times
//	consecutively - in 8-bit mode. If you're only using 8-bit mode, then it appears
//	that you can get away with one func-set, however I'd not rely on it...
//
//	So to set 4-bit mode, you need to send the commands one nibble at a time,
//	the same three times, but send the command to set it into 8-bit mode those
//	three times, then send a final 4th command to set it into 4-bit mode, and only
//	then can you flip the switch for the rest of the library to work in 4-bit
//	mode which sends the commands as 2 x 4-bit values.

  if (bits == 4)  // 4-bit initialization sequence
  {
    func = LCD_FUNC | LCD_FUNC_DL; // Set 8-bit mode 3 times
    lcdPut4Command(lcd, func >> 4);
    delay(30);
    lcdPut4Command(lcd, func >> 4);
    delay(30);
    lcdPut4Command(lcd, func >> 4);
    delay(30);
    func = LCD_FUNC; // 4th set: 4-bit mode
    lcdPut4Command(lcd, func >> 4);
    delay(30);
    lcd->bits = 4;
  }
  else  // 8-bit mode not supported
  {
    failure(TRUE, "setup: only 4-bit connection supported\n");
    func = LCD_FUNC | LCD_FUNC_DL;
    lcdPutCommand(lcd, func);
    delay(30);
    lcdPutCommand(lcd, func);
    delay(30);
    lcdPutCommand(lcd, func);
    delay(30);
  }

  if (lcd->rows > 1)  // For multi-line displays
  {
    func |= LCD_FUNC_N;
    lcdPutCommand(lcd, func);
    delay(35);
  }

  // Rest of the initialisation sequence
  lcdDisplay(lcd, TRUE);      // Turn display on
  lcdCursor(lcd, FALSE);      // Turn cursor off
  lcdCursorBlink(lcd, FALSE); // Turn blinking off
  lcdClear(lcd);              // Clear display

  lcdPutCommand(lcd, LCD_ENTRY | LCD_ENTRY_ID);     // Set entry mode
  lcdPutCommand(lcd, LCD_CDSHIFT | LCD_CDSHIFT_RL); // Set display shift
  // END lcdInit ------
  // -----------------------------------------------------------------------------
  // Start of game
  fprintf(stderr, "Printing welcome message on the LCD display ...\n");

  /*-------------------------------------------------------------------------------------*/
  lcdPuts(lcd, "Welcome to");      // Print welcome message
  lcdPosition(lcd, 1, 1);          // Move to second line
  lcdPuts(lcd, "MasterMind");      // Print game name
  delay(3000);                     // Wait 3seconds
  lcdClear(lcd);                   // Clear display
  lcdPuts(lcd,"Fatima");           // Print name
  delay(3000);                     // Wait 3 seconds
  lcdClear(lcd);                   // Clear display

  /*-------------------------------------------------------------------------------------*/

  /* initialise the secret sequence */
  if (!opt_s)  // If no secret sequence provided
    initSeq();  // Initialize random sequence
  if (debug)    // If debug mode
    showSeq(theSeq);  // Show secret sequence

  // optionally one of these 2 calls:
  lcdPuts(lcd, "Press enter");  // Prompt user
  lcdPosition(lcd, 0, 1);       // Move to second line
  lcdPuts(lcd, "to start");     // Continue prompt
  waitForEnter();               // Wait for enter key

  // -----------------------------------------------------------------------------
  // +++++ main loop
  // Turn LED off if was ON previous game
  digitalWrite(gpio, pinLED, LOW);    // Turn off green LED
  digitalWrite(gpio, pin2LED2, LOW);  // Turn off red LED

  // Main game loop starts here, the player has 5 attempts to guess the secret sequence
  while (!found && attempts < 5)  // Loop until found or 5 attempts
  {
    int turn = 0;  // Turn counter

    // clear the lcd from previous round
    lcdClear(lcd);

    // print the round number on the terminal
    printf("Round: %d\n", attempts += 1);  // Increment and print attempt count

    // Print the number of attempts on the next line
    char roundString[32];
    lcdPuts(lcd, "Starting");          // Print starting message
    lcdPosition(lcd, 0, 1);            // Move to second line
    sprintf(roundString, "Round: %d", attempts);  // Format round string
    lcdPuts(lcd, roundString);         // Print round number

    delay(3000);  // Wait 3 seconds

    // main loop for each turn inputting the sequence
    while (1)  // Loop for each turn
    {
      printf("Turn: %d\n", turn += 1);  // Increment and print turn count
      printf("Enter a sequence of %d numbers\n", SEQL);  // Prompt for input
      lcdClear(lcd);  // Clear display

      lcdPuts(lcd, "Press the button");  // Prompt for button press
      lcdPosition(lcd, 0, 1);           // Move to second line
      lcdPuts(lcd, "now");              // Continue prompt

      // Wait for 1 seconds
      delay(1000);

      // Clear the LCD screen
      lcdClear(lcd);

      // Time window of 5 seconds
      time_t startTime = time(NULL);  // Get start time
      time_t endTime = startTime + 5; // Calculate end time

      // Count of button presses
      int buttonPressCount = 0;

      while (time(NULL) < endTime) {  // Loop until timeout
          if (waitForButton(gpio, pinButton)) {  // Check for button press
              buttonPressCount++;                // Increment count
              printf("Button pressed %d times\n", buttonPressCount);  // Print count
              
              // Visual feedback
              digitalWrite(gpio, pinLED, HIGH);  // Turn on LED
              delay(300);                        // Wait
              digitalWrite(gpio, pinLED, LOW);   // Turn off LED
              
              // Update LCD display
              lcdClear(lcd);                     // Clear display
              char pressMsg[16];                 // Create message
              sprintf(pressMsg, "Pressed: %d", buttonPressCount);  // Format message
              lcdPuts(lcd, pressMsg);           // Print message
              
              // Wait for button release
              while (readButton(gpio, pinButton)) {  // While button pressed
                  delay(20);                        // Small delay
              }
              
              // Small delay between possible presses
              delay(100);
          }
          
          if (buttonPressCount >= 3) {  // If 3 presses reached
              break;                    // Exit loop
          }
      }

      // Print the number of button presses
      printf("Button pressed %d times\n", buttonPressCount);

      // Set redLED blink for 2 seconds to indicate the end of the time window
      digitalWrite(gpio, pin2LED2, HIGH);  // Turn on red LED
      delay(3000);                         // Wait 3 seconds
      digitalWrite(gpio, pin2LED2, LOW);   // Turn off red LED

      // Blink the number of times the button was pressed on green
      blinkN(gpio, pinLED, buttonPressCount);  // Blink green LED

      // Store the number of button presses in attSeq
      attSeq[turn - 1] = buttonPressCount;  // Store in attempt sequence
      // Repeat for a sequence of 3
      if (turn <= 3)  // If not all turns completed
      {
        // Delay before starting the next attempt
        delay(600);
      }
      if (turn == 3)  // If all turns completed
      {
        // blink red LED twice to indicate the end of the attempt
        blinkN(gpio, pin2LED2, 2);  // Blink red LED twice
        break;                      // Exit turn loop
      }
    }

    // Compare the sequence with the secret sequence
    int matches = countMatches(attSeq, theSeq);  // Count matches
    int approx = matches % 10;                   // Get approximate matches
    int exact = (matches - approx) / 10;         // Get exact matches

    printf("%d exact \n", exact);       // Print exact matches
    printf("%d approximate \n", approx); // Print approximate matches

    delay(600);  // Short delay

    // prints exact on the lcd
    lcdClear(lcd);  // Clear display
    blinkN(gpio, pinLED, exact);  // Blink green LED for exact matches
    sprintf(buf, "%d exact", exact);  // Format exact matches string
    lcdPosition(lcd, 1, 0);          // Move to first line
    lcdPuts(lcd, buf);               // Print exact matches

    // separator
    blinkN(gpio, pin2LED2, 1);  // Blink red LED once

    // prints approximate on the lcd
    blinkN(gpio, pinLED, approx);  // Blink green LED for approximate matches
    sprintf(buf, "%d approximate", approx);  // Format approximate matches string
    lcdPosition(lcd, 1, 1);                 // Move to second line
    lcdPuts(lcd, buf);                      // Print approximate matches

    delay(2000);  // Wait 2 second

    lcdClear(lcd);  // Clear display

    if (exact == 3)  // If all matches exact (win condition)
    {
      found = 1;  // Set found flag
      break;      // Exit game loop
    }
    else
    {
      // Clear the sequence
      for (int i = 0; i < SEQL; i++)  // Loop through sequence
      {
        attSeq[i] = 0;  // Reset attempt sequence
      }
    }
    blinkN(gpio, pin2LED2, 3);  // Blink red LED three times

    delay(600);  // Short delay
    printf("Starting next round\n");  // Print message
    delay(3000);  // Wait 3 seconds
  }

  if (found)  // If player won
  {
    printf("SUCCESS\n");  // Print success
    lcdPuts(lcd, "SUCCESS");  // Print success on LCD

    // Wait for a short delay
    usleep(500000);

    // Print the number of attempts on the next line
    lcdPosition(lcd, 0, 1);  // Move to second line
    char attemptsString[32];  // Create string
    sprintf(attemptsString, "Attempts: %d", attempts);  // Format attempts string
    lcdPuts(lcd, attemptsString);  // Print attempts

    // Blink green LED three times
    digitalWrite(gpio, pin2LED2, HIGH);  // Turn on red LED
    blinkN(gpio, pinLED, 3);             // Blink green LED three times

    // Delay before clearing LCD
    usleep(500000);
    lcdClear(lcd);  // Clear display

    lcdPuts(lcd, "Ending game");  // Print ending message
    usleep(1000000);              // Wait 1 second

    // Clear LCD
    lcdClear(lcd);                // Clear display
    writeLED(gpio, pin2LED2, 0);  // Turn off red LED
  }
  else  // If player lost
  {
    lcdClear(lcd);  // Clear display
    fprintf(stdout, "Sequence not found\n");  // Print failure
    lcdPuts(lcd, "YOU LOSE!");               // Print lose message

    // Delay before clearing LCD
    delay(5000);  // Wait 5 seconds
    lcdClear(lcd);  // Clear display

    lcdPuts(lcd, "Ending game");  // Print ending message
    usleep(1000000);              // Wait 1 second

    // Clear LCD
    lcdClear(lcd);                // Clear display
    writeLED(gpio, pin2LED2, 0);  // Turn off red LED
  }

  // Free memory
  free(theSeq);  // Free secret sequence
  free(seq1);    // Free sequence 1
  free(seq2);    // Free sequence 2
  free(cpy1);    // Free copy 1
  free(cpy2);    // Free copy 2
  free(attSeq);  // Free attempt sequence
  free(lcd);     // Free LCD structure

  return 0;  // Exit successfully
}