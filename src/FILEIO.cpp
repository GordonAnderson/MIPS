#include <Arduino.h>
#include "SD.h"
#include "Adafruit_ILI9340.h"
#include "Variants.h"
#include "AtomicBlock.h"

extern bool SDcardPresent;

// Forward declarations for functions used before definition
uint16_t read16(File f);
uint32_t read32(File f);
//
// BMP image loading functions
//

// This function opens a Windows Bitmap (BMP) file and
// displays it at the given coordinates.  It's sped up
// by reading many pixels worth of data at a time
// (rather than pixel by pixel).  Increasing the buffer
// size takes more of the Arduino's precious RAM but
// makes loading a little faster.  20 pixels seems a
// good balance.

// MIPS display is 320 x 240 pixels in size.
// This function requires the bmp file to be 24 bit
// depth and use no compression.

#define BUFFPIXEL 20

// Returns false if any error is detected
bool bmpDraw(char *filename, uint8_t x, uint8_t y) 
{
  File     bmpFile;
  int      bmpWidth, bmpHeight;   // W+H in pixels
  uint8_t  bmpDepth;              // Bit depth (currently must be 24)
  uint32_t bmpImageoffset;        // Start of image data in file
  uint32_t rowSize;               // Not always = bmpWidth; may have padding
  uint8_t  sdbuffer[3*BUFFPIXEL]; // pixel buffer (R+G+B per pixel)
  uint8_t  buffidx = sizeof(sdbuffer); // Current position in sdbuffer
  boolean  goodBmp = false;       // Set to true on valid header parse
  boolean  flip    = true;        // BMP is stored bottom-to-top
  int      w, h, row, col;
  uint8_t  r, g, b;
  uint32_t pos = 0;

  if((x >= tft.width()) || (y >= tft.height())) return(false);

  // Open requested file on SD card
  if (!(bmpFile = SD.open(filename)))
  {
    return(false);
  }

  // Parse BMP header
  if(read16(bmpFile) == 0x4D42) 
  { // BMP signature
    read32(bmpFile);
    (void)read32(bmpFile); // Read & ignore creator bytes
    bmpImageoffset = read32(bmpFile); // Start of image data
    // Read DIB header
    read32(bmpFile);
    bmpWidth  = read32(bmpFile);
    bmpHeight = read32(bmpFile);
    if(read16(bmpFile) == 1) 
    { // # planes -- must be '1'
      bmpDepth = read16(bmpFile); // bits per pixel
      if((bmpDepth == 24) && (read32(bmpFile) == 0)) 
      { // 0 = uncompressed

        goodBmp = true; // Supported BMP format -- proceed!
        // BMP rows are padded (if needed) to 4-byte boundary
        rowSize = (bmpWidth * 3 + 3) & ~3;
        // If bmpHeight is negative, image is in top-down order.
        // This is not canon but has been observed in the wild.
        if(bmpHeight < 0) 
        {
          bmpHeight = -bmpHeight;
          flip      = false;
        }

        // Crop area to be loaded
        w = bmpWidth;
        h = bmpHeight;
        if((x+w-1) >= tft.width())  w = tft.width()  - x;
        if((y+h-1) >= tft.height()) h = tft.height() - y;

        // Set TFT address window to clipped image bounds
        tft.setAddrWindow(x, y, x+w-1, y+h-1);

        for (row=0; row<h; row++) 
        { // For each scanline...
          // Image loading can take a long time so to prevent
          // communications timeouts call the serial processor 
          // every 10 scan lines.
          if(row > 1) if((row % 10) == 0) ProcessSerial();
          // Seek to start of scan line.  It might seem labor-
          // intensive to be doing this on every line, but this
          // method covers a lot of gritty details like cropping
          // and scanline padding.  Also, the seek only takes
          // place if the file position actually needs to change
          // (avoids a lot of cluster math in SD library).
          if(flip) // Bitmap is stored bottom-to-top order (normal BMP)
            pos = bmpImageoffset + (bmpHeight - 1 - row) * rowSize;
          else     // Bitmap is stored top-to-bottom
            pos = bmpImageoffset + row * rowSize;
          if(bmpFile.position() != pos) 
          { // Need seek?
            bmpFile.seek(pos);
            buffidx = sizeof(sdbuffer); // Force buffer reload
          }
          for (col=0; col<w; col++) 
          { // For each pixel...
            // Time to read more pixel data?
            if (buffidx >= sizeof(sdbuffer)) 
            { // Indeed
              bmpFile.read(sdbuffer, sizeof(sdbuffer));
              buffidx = 0; // Set index to beginning
            }
            // Convert pixel from BMP to TFT format, push to display
            b = sdbuffer[buffidx++];
            g = sdbuffer[buffidx++];
            r = sdbuffer[buffidx++];
            tft.pushColor(tft.Color565(r,g,b));
          } // end pixel
        } // end scanline
      } // end goodBmp
    }
  }
  bmpFile.close();
  if(!goodBmp) return(false);
  return(true);
}

// This function reports details of the bmp immage file as well
// defining the MIPS display requirements.

void bmpReport(char *filename) 
{
  File     bmpFile;
  int      bmpWidth, bmpHeight;   // W+H in pixels
  uint8_t  bmpDepth;              // Bit depth (currently must be 24)
  uint32_t bmpImageoffset;        // Start of image data in file
  boolean  goodBmp = false;       // Set to true on valid header parse


  serial->println();
  serial->println("MIPS display details:");
  serial->println("  display size: 320 x 240");
  serial->println("  color graphics");
  serial->println("  bmp file must have 24 bit depth");
  serial->println("  and use no compression");

  
  serial->println();
  serial->print("Image file '");
  serial->print(filename);
  serial->println('\'');

  // Open requested file on SD card
  if (!(bmpFile = SD.open(filename)))
  {
    serial->print("File not found");
    return;
  }

  // Parse BMP header
  if(read16(bmpFile) == 0x4D42) 
  { // BMP signature
    serial->print("File size: "); serial->println(read32(bmpFile));
    (void)read32(bmpFile); // Read & ignore creator bytes
    bmpImageoffset = read32(bmpFile); // Start of image data
    serial->print("Image Offset: "); serial->println(bmpImageoffset, DEC);
    // Read DIB header
    serial->print("Header size: "); serial->println(read32(bmpFile));
    bmpWidth  = read32(bmpFile);
    bmpHeight = read32(bmpFile);
    if(read16(bmpFile) == 1) 
    { // # planes -- must be '1'
      bmpDepth = read16(bmpFile); // bits per pixel
      serial->print("Bit Depth: "); serial->println(bmpDepth);
      if((bmpDepth == 24) && (read32(bmpFile) == 0)) 
      { // 0 = uncompressed

        goodBmp = true; // Supported BMP format -- proceed!
        serial->print("Image size: ");
        serial->print(bmpWidth);
        serial->print('x');
        serial->println(bmpHeight);
        serial->println("BMP format is valid.");
      } // end goodBmp
    }
  }
  bmpFile.close();
  if(!goodBmp) serial->println("BMP format not recognized.");
}

// These read 16- and 32-bit types from the SD card file.
// BMP data is stored little-endian, Arduino is little-endian too.
// May need to reverse subscript order if porting elsewhere.

uint16_t read16(File f) 
{
  uint16_t result;
  ((uint8_t *)&result)[0] = f.read(); // LSB
  ((uint8_t *)&result)[1] = f.read(); // MSB
  return result;
}

uint32_t read32(File f) 
{
  uint32_t result;
  ((uint8_t *)&result)[0] = f.read(); // LSB
  ((uint8_t *)&result)[1] = f.read();
  ((uint8_t *)&result)[2] = f.read();
  ((uint8_t *)&result)[3] = f.read(); // MSB
  return result;
}

//
// End of BMP functions
//

// The following function support reading and writting the EEPROM module memory to
// the SD card or to the MIPS host app using the USB interface.

// Compute 8 bit CRC of buffer
byte ComputeCRC(byte *buf, int bsize)
{
  byte generator = 0x1D;
  byte crc = 0;

  for(int i=0; i<bsize; i++)
  {
    crc ^= buf[i];
    for(int j=0; j<8; j++)
    {
      if((crc & 0x80) != 0)
      {
        crc = ((crc << 1) ^ generator);
      }
      else
      {
        crc <<= 1;
      }
    }
  }
  return crc;
}

// Compute CRC one byte at a time
void ComputeCRCbyte(byte *crc, byte by)
{
  byte generator = 0x1D;

  *crc ^= by;
  for(int j=0; j<8; j++)
  {
    if((*crc & 0x80) != 0)
    {
      *crc = ((*crc << 1) ^ generator);
    }
    else
    {
      *crc <<= 1;
    }
  }
}

// Module EEPROM image size, and where the module name sits in it: every module's EEPROM
// structure starts with int16_t Size then char Name[20].
#define MODEEPROMSIZE   512
#define MODNAMEOFFSET   2
#define MODNAMELEN      20

// True if addr is one of the module EEPROM addresses (ModuleAddresses, Variants.cpp).
static bool ValidModuleAddress(int addr)
{
  for(int i=0; i<NumModAdd; i++) if(ModuleAddresses[i] == addr) return true;
  return false;
}

// Reads the module name from a module's EEPROM into name (MODNAMELEN+1 bytes, always
// terminated). Restores the board select. Returns 0 if the EEPROM answered.
static int ReadModuleName(uint8_t board, uint8_t EEPROMadd, char *name)
{
  int cb = SelectedBoard();
  SelectBoard(board);
  int err = ReadEEPROM(name, EEPROMadd, MODNAMEOFFSET, MODNAMELEN);
  SelectBoard(cb);
  name[MODNAMELEN] = 0;
  return err;
}

// True if the name in an EEPROM image matches the name in the module's EEPROM.
static bool ModuleNameMatches(uint8_t *image, uint8_t board, uint8_t EEPROMadd)
{
  char name[MODNAMELEN+1];

  if(ReadModuleName(board, EEPROMadd, name) != 0) return false;
  return strncmp(name, (char *)&image[MODNAMEOFFSET], MODNAMELEN) == 0;
}

// Reads a full EEPROM image from an open file. Returns 0 if MODEEPROMSIZE bytes were read.
static int ReadEEPROMimage(File &file, uint8_t *buf)
{
  int i,fVal;

  for(i=0; i<MODEEPROMSIZE; i++)
  {
    if((fVal = file.read()) == -1) break;
    buf[i] = fVal;
  }
  if(i != MODEEPROMSIZE) return ERR_READINGSD;
  return 0;
}

// Writes an EEPROM image to a module, restoring the board select. Returns 0 if written.
static int WriteEEPROMimage(uint8_t *buf, uint8_t board, uint8_t EEPROMadd)
{
  int cb = SelectedBoard();
  SelectBoard(board);
  int err = WriteEEPROM(buf, EEPROMadd, 0, MODEEPROMSIZE);
  SelectBoard(cb);
  if(err != 0) return ERR_EEPROMWRITE;
  return 0;
}

// This function reads the EEPROM contents from the selected module and writes
// the data to a file on the SD card. If the file is present it will be overwritten.
// Restores the board select. Returns 0 if the operation completes with no errors.
int SaveEEPROMtoSD(char *FileName, uint8_t board, uint8_t EEPROMadd)
{
  uint8_t buf[MODEEPROMSIZE];
  File    file;
  int     cb,err;
    
  if(!SDcardPresent) return ERR_NOSDCARD;
  // Read the EEPROM
  cb = SelectedBoard();
  SelectBoard(board);
  err = ReadEEPROM(buf, EEPROMadd, 0, MODEEPROMSIZE);
  SelectBoard(cb);
  if(err != 0) return ERR_EEPROMREAD;
  // Write the data to SD card
  AtomicBlock< Atomic_RestoreState > a_Block;
  SD.begin(_sdcs);
  // Remove the existing file, FILE_WRITE appends
  SD.remove(FileName);
  if(!(file=SD.open(FileName,FILE_WRITE))) return ERR_CANTCREATEFILE;
  size_t n = file.write((byte *)buf,MODEEPROMSIZE);
  file.close();
  // A full or failing card can write fewer bytes than asked for
  if(n != MODEEPROMSIZE) return ERR_WRITINGSD;
  return(0);
}

// This function writes the EEPROM contents on the selected module from the
// the selected file on the SD card. Unless force is true the module name in the
// file must match the name in the module's EEPROM. Only the EEPROM is changed, the
// module uses the new data after RESTOREM,<type> or a reboot.
// Restores the board select. Returns 0 if the operation completes with no errors.
int LoadEEPROMfromSD(char *FileName, uint8_t board, uint8_t EEPROMadd, bool force)
{
  uint8_t buf[MODEEPROMSIZE];
  File    file;
  int     err;
    
  // Read file from SD card
  if(!SDcardPresent) return ERR_NOSDCARD;
  {
     AtomicBlock< Atomic_RestoreState > a_Block;
     SD.begin(_sdcs);
     if(!(file=SD.open(FileName,FILE_READ))) return ERR_CANTOPENFILE;
     err = ReadEEPROMimage(file, buf);
     file.close();
  }
  if(err != 0) return err;
  if(!force && !ModuleNameMatches(buf, board, EEPROMadd)) return ERR_MODNAMEMISMATCH;
  return WriteEEPROMimage(buf, board, EEPROMadd);
}

// Reads the SAVEMOD/LOADMOD arguments from the ring buffer:
// FileName,Board (A or B),Address (hex, a module EEPROM address)[,FORCE]
// FORCE is accepted only when allowForce is true. Returns false on a bad argument, after
// discarding the rest of the line so the leftover tokens are not read as a new command.
static bool GetModuleFileArgs(String &FileName, int &brd, int &add, bool allowForce, bool &force)
{
  char *Token,Module;
  bool eol = false;
  // Next token, NULL at the end of the line
  auto next = [&]() -> char * {
    if(eol) return NULL;
    char *t = GetToken(true);
    if((t == NULL) || (t[0] == '\n')) { eol = true; return NULL; }
    return t;
  };
  // Bad argument: drop the rest of the line
  auto fail = [&]() -> bool {
    while(next() != NULL);
    return false;
  };

  force = false;
  next();
  if((Token = next()) == NULL) return fail();
  FileName = Token;
  next();
  if((Token = next()) == NULL) return fail();
  Module = toupper(Token[0]);
  if(((Module != 'A') && (Module != 'B')) || (Token[1] != 0)) return fail();
  brd = (Module == 'B') ? 1 : 0;
  next();
  if((Token = next()) == NULL) return fail();
  if(sscanf(Token,"%x",&add) != 1) return fail();
  if(!ValidModuleAddress(add)) return fail();
  if((Token = next()) == NULL) return true;          // end of line
  if(!allowForce || (Token[0] != ',')) return fail();
  if((Token = next()) == NULL) return fail();
  if(strcasecmp(Token,"FORCE") != 0) return fail();
  force = true;
  if(next() != NULL) return fail();
  return true;
}

// SAVEMOD,FileName,Board (A or B),Address (hex)
// Saves a module's EEPROM to a file on the SD card.
void EEPROMtoSD(void)
{
  String FileName;
  int    add,err,brd;
  bool   force;

  if(!GetModuleFileArgs(FileName, brd, add, false, force)) BADARG;
  if((err = SaveEEPROMtoSD((char *)FileName.c_str(), brd, add)) != 0)
  {
    SetErrorCode(err);
    SendNAK;
    return;
  }
  SendACK;
}

// LOADMOD,FileName,Board (A or B),Address (hex)[,FORCE]
// Writes a module's EEPROM from a file on the SD card. The module name in the file must
// match the module's EEPROM; FORCE skips that check, to recover a blank or corrupted
// EEPROM. Only the EEPROM changes, send RESTOREM,<type> or reboot to use the new data.
void SDtoEEPROM(void)
{
  String FileName;
  int    add,err,brd;
  bool   force;

  if(!GetModuleFileArgs(FileName, brd, add, true, force)) BADARG;
  if((err = LoadEEPROMfromSD((char *)FileName.c_str(), brd, add, force)) != 0)
  {
    SetErrorCode(err);
    SendNAK;
    return;
  }
  SendACK;
}

// Lists all files found on the SD card
void ListFiles(void)
{
  File root, entry;

  if (!SDcardPresent)
  {
    SetErrorCode(ERR_NOSDCARD);
    SendNAK;
    return;
  }
  {
    AtomicBlock< Atomic_RestoreState > a_Block;
    SD.begin(_sdcs);
    root = SD.open("/", FILE_READ);
    root.rewindDirectory();
  }
  SendACKonly;
  while (true)
  {
    {
      AtomicBlock< Atomic_RestoreState > a_Block;
      entry = root.openNextFile();
    }
    if (!entry) break;
    serial->print(entry.name());
    serial->print(", ");
    serial->println(entry.size());
    {
      // Each openNextFile() allocates a 48 byte SdFile, close() frees it. Without it DIR lost
      // 48 bytes of RAM per file listed, every call.
      AtomicBlock< Atomic_RestoreState > a_Block;
      entry.close();
    }
  }
    {
      AtomicBlock< Atomic_RestoreState > a_Block;
      root.close();  
    }
}

// Create an empty file
void CreateFile(char *FileName)
{
  File  file;
  if (!SDcardPresent) ERR(ERR_NOSDCARD);
  SD.begin(_sdcs);
  // NAK if file name is too long
  if(strlen(FileName) > 20) ERR(ERR_FILENAMETOOLONG);
  if(SD.exists(FileName)) ERR(ERR_CANTCREATEFILE);
  // Open the file
  if(!(file = SD.open(FileName, FILE_WRITE))) ERR(ERR_CANTOPENFILE);
  // Write comment to file and close
  file.print("# Created file: ");
  file.println(FileName);
  file.close();
  SendACK;
}

void AddFile(void)
{
  char        *tkn,c;
  File  file;

  while(true)
  {
     // Read the file name and open file
     if((tkn = TokenFromCommandLine(',')) == NULL) break;
     SD.begin(_sdcs);
     if(!SD.exists(tkn)) ERR(ERR_CANTOPENFILE);
     if(!(file = SD.open(tkn, FILE_WRITE))) ERR(ERR_CANTOPENFILE);
     // Read from ring buffer and write to file until end of line
     RB_Get(&RB);
     while(true)
     {
       c = RB_Get(&RB);
       if(c==0xFF) break;
       if(c == '\n') break;
       file.write(c);
     }
     file.write('\n');
     file.close();
     SendACK;
     return;
  }
  BADARG;
}

void MoreFile(char *FileName)
{
  File  file;
  char  c;

  SD.begin(_sdcs);
  if(!SD.exists(FileName)) ERR(ERR_CANTOPENFILE);
  if(!(file = SD.open(FileName, FILE_READ))) ERR(ERR_CANTOPENFILE);
  while(file.available() > 0)
  {
    c = file.read();
    serial->write(c);
  }
  file.close();
  SendACK;
}

void ReadLine(char *FileName, char *line)
{
  String Token;
  File  file;
  char  c;
  int   i=0,il;

  Token = line;
  il = Token.toInt();
  SD.begin(_sdcs);
  if(!SD.exists(FileName)) ERR(ERR_CANTOPENFILE);
  if(!(file = SD.open(FileName, FILE_READ))) ERR(ERR_CANTOPENFILE);
  while(file.available() > 0)
  {
    c = file.read();
    if(i == il) serial->write(c);
    if(c == '\n') i++;
    if(i > il) break;
  }
  if(il > i) serial->println("EOL");
  file.close();
  SendACK;

}

File root;
int DeletedCount = 0;
int FolderDeleteCount = 0;
int FailCount = 0;
String rootpath = "/";

void rm(File dir, String tempPath) {
  while(true) {
    WDT_Restart(WDT);
    File entry =  dir.openNextFile();
    String localPath;

    serial->println("");
    if (entry) {
      if ( entry.isDirectory() )
      {
        localPath = tempPath + entry.name() + rootpath + '\0';
        char folderBuf[localPath.length()];
        localPath.toCharArray(folderBuf, localPath.length() );
        rm(entry, folderBuf);


        if( SD.rmdir( folderBuf ) )
        {
          serial->print("Deleted folder ");
          serial->println(folderBuf);
          FolderDeleteCount++;
        } 
        else
        {
          serial->print("Unable to delete folder ");
          serial->println(folderBuf);
          FailCount++;
        }
      } 
      else
      {
        localPath = tempPath + entry.name() + '\0';
        char charBuf[localPath.length()];
        localPath.toCharArray(charBuf, localPath.length() );

        if( SD.remove( charBuf ) )
        {
          serial->print("Deleted ");
          serial->println(localPath);
          DeletedCount++;
        } 
        else
        {
          serial->print("Failed to delete ");
          serial->println(localPath);
          FailCount++;
        }

      }
      entry.close();   // Frees the SdFile openNextFile() allocated, it leaked RAM per entry
    } 
    else {
      // break out of recursion
      break;
    }
  }
}

void DeleteFile(char *FileName)
{
  if(!SDcardPresent)
  {
    SetErrorCode(ERR_NOSDCARD);
    SendNAK;
    return;
  }
  SD.begin(_sdcs);
  if(strcmp(FileName,"*") == 0)
  {
    // Delete all files on SD card
    root = SD.open("/");
    delay(2000);
    WDT_Restart(WDT);

    rm(root, rootpath);
    SendACK;
    return;
  }
  AtomicBlock< Atomic_RestoreState > a_Block;
  // Remove the existing default.cfg file
  SD.remove(FileName); 
  SendACK; 
}

// This function will send the selected file to the USB port. The file is assumed to
// be binary and its contents are converted to hex and send. after the ACK is sent.
// After the ACK, the files size is sent as an ascii string with a EOL termination, then
// the data block is sent as ascii hex followed by a EOL, and finally the 8 bit CRC is
// sent as a byte followed by a EOL.
void GetFile(char *FileName)
{
  byte     b,crc=0;
  int      i,fVal,fsize;
  File     file;
  char     sbuf[3];
  uint32_t start;
    
  // Open the file and read its size
  // Read file from SD card
  if(!SDcardPresent)
  {
    SetErrorCode(ERR_NOSDCARD);
    SendNAK;
    return;
  }
  {
    AtomicBlock< Atomic_RestoreState >   a_Block;
    SD.begin(_sdcs);
    // Open the file
    if(!(file=SD.open(FileName,FILE_READ)))
    {
      SetErrorCode(ERR_CANTOPENFILE);
      SendNAK;
      return;
    }
    SendACK;
    serial->println(fsize = file.size());
  }
  // read the data
  for(i=0; i<fsize; i++)
  {
    {
      AtomicBlock< Atomic_RestoreState >   a_Block;
      fVal = file.read();
    }
    if(fVal == -1) break;
    b = fVal;
    ComputeCRCbyte(&crc,b);
    sprintf(sbuf,"%02x",b);
    serial->print(sbuf);
    if((i>0) && ((i%1024) == 0))
    {
      // Halt and wait for "Next" request. Timeout after
      // 10 sec with no ation and exit
      start = millis();
      while(RB.Commands == 0)
      {
         if(millis() > start + 10000)
         {
            AtomicBlock< Atomic_RestoreState >   a_Block;
            serial->println("\nFile sending to host timedout!");
            file.close();
            return;
         }
         ReadAllSerial();
      }
      GetToken(false);
      GetToken(false);
    }
  }
  serial->println("");
  serial->println(crc);
  {
    AtomicBlock< Atomic_RestoreState >   a_Block;
    file.close();
  }
  serial->print(FileName);
  serial->println(" file send to host!");
}

// The function will receive a file from the USB connected host. The file must be sent
// in hex and use the following format:
// First the file name and file size, in bytes (decimal) are sent. If the file can
// be created an ACK is sent to the host otherwise a NAK is sent. The process stops
// if a NAK is sent. 
// If an ACK is sent to the host then the host will send the data for the body of the 
// file in hex. After all the data is sent then a 8 bit CRC is sent, in decimal. If the
// crc is correct the file will be saved.
// If the file is already present it will be overwitten.
void PutFile(char * FileName,char *Fsize)
{
  File   file;
  String sToken;
  int    numBytes,val,tcrc;
  char   c,buf[3],*Token;
  byte   b,crc=0;
  uint32_t start;
  
  if(!SDcardPresent)
  {
    SetErrorCode(ERR_NOSDCARD);
    SendNAK;
    return;
  }
  {
    AtomicBlock< Atomic_RestoreState >   a_Block;
    SD.begin(_sdcs);
    // Remove the existing file
    SD.remove(FileName);
    // Open file and write config structure to disk
    if(!(file=SD.open(FileName,FILE_WRITE)))
    {
      SetErrorCode(ERR_CANTCREATEFILE);
      SendNAK;
      return;
    }
  }
  sToken = Fsize;
  numBytes = sToken.toInt();
  SendACK;
  for(int i=0; i<numBytes; i++)
  {
    start = millis();
    // Get two bytes from input ring buffer and scan to byte
    while((c = RB_Get(&RB)) == 0xFF) { ReadAllSerial(); if(millis() > start + 10000) goto TimeoutExit; }
    buf[0] = c;
    while((c = RB_Get(&RB)) == 0xFF) { ReadAllSerial(); if(millis() > start + 10000) goto TimeoutExit; }
    buf[1] = c;
    buf[2] = 0;
    sscanf(buf,"%x",&val);
    b = val;
    {
      AtomicBlock< Atomic_RestoreState >   a_Block;
      file.write(b);
    }
    ComputeCRCbyte(&crc,b);
    WDT_Restart(WDT);
    if((i>0) && (numBytes > 512) && (((i+1)%512)==0)) serial->println("Next");
  }
  {
    AtomicBlock< Atomic_RestoreState >   a_Block;
    file.close();
  }
  // Now we should see an EOL, \n
  start = millis();
  while((c = RB_Get(&RB)) == 0xFF) { ReadAllSerial(); if(millis() > start + 10000) goto TimeoutExit; }
  if(c == '\n')
  {
    // Get CRC and test, if ok exit else delete file and exit
    while((Token = GetToken(true)) == NULL) { ReadAllSerial(); if(millis() > start + 10000) goto TimeoutExit; }
    sscanf(Token,"%d",&tcrc);
    while((Token = GetToken(true)) == NULL) { ReadAllSerial(); if(millis() > start + 10000) goto TimeoutExit; }
    if((Token[0] == '\n') && (crc == tcrc)) 
    {
       serial->print(FileName);
       serial->println(" file received from host and saved.");
       return;
    }
  }
  serial->println("\nError during file receive from host!");
  {
    AtomicBlock< Atomic_RestoreState >   a_Block;
    SD.remove(FileName);
  }
  return;
TimeoutExit:
  {
    AtomicBlock< Atomic_RestoreState >   a_Block;
    file.close();
    SD.remove(FileName);
  }
  serial->println("\nFile receive from host timedout!");
  return;
}

// Builds the SAVEALL/LOADALL file name for a module: first three characters of the
// module name, _, board A or B, _, EEPROM address in hex, for example DCb_A_52.
static void ModuleFileName(char *filename, const char *modname, int board, uint8_t addr)
{
  for(int i=0; i<3; i++) filename[i] = modname[i];
  filename[3] = '_';
  filename[4] = board ? 'B' : 'A';
  filename[5] = '_';
  sprintf(&filename[6],"%02x",addr);
}

// SAVEALL
// This function will save all the module's EEPROM data to files on the SD card.
// All modules found are saved with the following naming convention:
// Name_board_add where
// Name = first three chars for name found in EEPROM
// board = A or B
// add = hex address of EEPROM
// Prints a line per module, then ACK, or NAK on the first error.
void SaveAlltoSD(void)
{
  char    filename[10];
  char    name[MODNAMELEN+1];
  int     err;

  if(!SDcardPresent)
  {
    SetErrorCode(ERR_NOSDCARD);
    SendNAK;
    return;
  }
  for(int i=0; i<NumModAdd; i++)
  {
    for(int board=0; board<2; board++)
    {
      if((board == 1) && !MIPSconfigData.UseBRDSEL) continue;
      if(ReadModuleName(board, ModuleAddresses[i], name) != 0) continue;
      ModuleFileName(filename, name, board, ModuleAddresses[i]);
      serial->print("Saving: ");
      serial->println(filename);
      if((err = SaveEEPROMtoSD(filename, board, ModuleAddresses[i])) != 0)
      {
        SetErrorCode(err);
        SendNAK;
        return;   
      }
    }
  }
  SendACK;
}

// LOADALL
// This function will search the SD card for files with the following format:
// Name_board_add where
// Name = first three chars for name found in EEPROM
// board = A or B
// add = hex address of EEPROM
// A 512 byte file is written to the module EEPROM when the module is present (board B
// only when board select is in use) and the module name in the file matches the name in
// the module's EEPROM. Prints a line per file, then ACK, or NAK if any write failed.
// Only the EEPROMs change, reboot to use the new data.
void LoadAllfromSD(void)
{
  File    root, entry;
  int     board, addr, err, lastErr = 0;
  uint8_t buf[MODEEPROMSIZE];
  char    fname[13];

  if (!SDcardPresent)
  {
    SetErrorCode(ERR_NOSDCARD);
    SendNAK;
    return;
  }
  // Init the card once, the files are read through the open directory scan
  SD.begin(_sdcs);
  if(!(root = SD.open("/", FILE_READ)))
  {
    SetErrorCode(ERR_CANTOPENFILE);
    SendNAK;
    return;
  }
  root.rewindDirectory();
  while (true)
  {
    if (!(entry = root.openNextFile())) break;
    strncpy(fname, entry.name(), sizeof(fname)-1);
    fname[sizeof(fname)-1] = 0;
    // Test the name to see if its a valid filename
    if((strlen(fname) != 8) || (fname[3] != '_') || (fname[5] != '_') || (entry.size() != MODEEPROMSIZE) || entry.isDirectory()) { entry.close(); continue; }
    if((toupper(fname[4]) != 'A') && (toupper(fname[4]) != 'B')) { entry.close(); continue; }
    board = (toupper(fname[4]) == 'B') ? 1 : 0;
    if((board == 1) && !MIPSconfigData.UseBRDSEL) { entry.close(); continue; }
    if((sscanf(&fname[6],"%x",&addr) != 1) || !ValidModuleAddress(addr)) { entry.close(); continue; }
    err = ReadEEPROMimage(entry, buf);
    entry.close();
    serial->print(fname);
    if(err == 0)
    {
      if(!ModuleNameMatches(buf, board, addr))
      {
        serial->println(": skipped, module not present or name does not match");
        continue;
      }
      err = WriteEEPROMimage(buf, board, addr);
    }
    if(err != 0)
    {
      serial->print(": error ");
      serial->println(err);
      lastErr = err;
      continue;
    }
    serial->println(": written");
  }
  root.close();
  if(lastErr != 0)
  {
    SetErrorCode(lastErr);
    SendNAK;
    return;
  }
  SendACK;
}

// This function will send the selected EEPROM contents to the host using the
// active serial port. The data is converted to an ASCII hex block and sent using
// the protocol described above. The MIPS host app is designed to use this function.
// brd is A or B
// add is a module EEPROM address in hex (ModuleAddresses: 0x50, 0x52, 0x54, 0x56, 0x60, 0x62)
void EEPROMtoSerial(char *brd, char *add)
{
  char sbuf[3];
  int  addr,board;
  byte buf[512];

  // Check the inputs and exit if error
  if((sscanf(add,"%x",&addr) != 1) || ((toupper(brd[0]) != 'A') && (toupper(brd[0]) != 'B')) || !ValidModuleAddress(addr))
  {
      SetErrorCode(ERR_BADARG);
      SendNAK;
      return;       
  }
  board = 0;
  if(toupper(brd[0]) == 'B') board = 1;
  // Read the EEPROM data, restoring the board select
  int cb = SelectedBoard();
  SelectBoard(board);
  int err = ReadEEPROM(buf, addr, 0, 512);
  SelectBoard(cb);
  if(err != 0) 
  {
    SetErrorCode(ERR_EEPROMREAD);
    SendNAK;
    return;
  }
  SendACK;
  // Send the filesize
  serial->println(512);
  // Send the data as hex
  for(int i=0; i<512; i++)
  {
    sprintf(sbuf,"%02x",buf[i]);
    serial->print(sbuf);
  }
  serial->println("");
  // Send the CRC then exit
  serial->println(ComputeCRC(buf,512));
}

// This function will receive the selected EEPROM contents from the host using the
// active serial port. The data is converted to an ASCII hex block and sent using
// the protocol described above. The MIPS host app is designed to use this function.
// brd is A or B
// add is a module EEPROM address in hex (ModuleAddresses: 0x50, 0x52, 0x54, 0x56, 0x60, 0x62)
void SerialtoEEPROM(char *brd, char *add)
{
  char sbuf[3],*Token,c;
  int  addr,board,numBytes,val,crc;
  byte buf[512];
  uint32_t start;

  // Check the inputs and exit if error
  if((sscanf(add,"%x",&addr) != 1) || ((toupper(brd[0]) != 'A') && (toupper(brd[0]) != 'B')) || !ValidModuleAddress(addr))
  {
      SetErrorCode(ERR_BADARG);
      SendNAK;
      return;       
  }
  board = 0;
  if(toupper(brd[0]) == 'B') board = 1;
  SendACK;
  start = millis();
  // Receive the number of bytes
  while((Token = GetToken(true)) == NULL) { ReadAllSerial(); if(millis() > start + 10000) goto TimeoutS2E; }
  sscanf(Token,"%d",&numBytes); 
  GetToken(true); // Get the \n and toss
  // Read the data block
  for(int i=0; i<numBytes; i++)
  {
    start = millis();
    // Get two bytes from input ring buffer and scan to byte
    while((c = RB_Get(&RB)) == 0xFF) { ReadAllSerial(); if(millis() > start + 10000) goto TimeoutS2E; }
    sbuf[0] = c;
    while((c = RB_Get(&RB)) == 0xFF) { ReadAllSerial(); if(millis() > start + 10000) goto TimeoutS2E; }
    sbuf[1] = c;
    sbuf[2] = 0;
    sscanf(sbuf,"%x",&val);
    buf[i & 511] = val;
  }
  start = millis();
  // Now we should see an EOL, \n
  while((c = RB_Get(&RB)) == 0xFF) { ReadAllSerial(); if(millis() > start + 10000) goto TimeoutS2E; }
  if(c == '\n')
  {
    // Get CRC and test
    while((Token = GetToken(true)) == NULL) { ReadAllSerial(); if(millis() > start + 10000) goto TimeoutS2E; }
    sscanf(Token,"%d",&crc);
    while((Token = GetToken(true)) == NULL) { ReadAllSerial(); if(millis() > start + 10000) goto TimeoutS2E; }
    if((Token[0] == '\n') && (crc == ComputeCRC(buf,512)))
    {
      // Write the EEPROM buffer
      if(WriteEEPROMimage(buf, board, addr) == 0)
      {
        serial->println("EPROM data written!");
        return;
      }
    }
  }
  serial->println("Unable to write to EEPROM!");
  return;
TimeoutS2E:
  serial->println("\nEEPROM data receive from host timedout!");
  return;
}
