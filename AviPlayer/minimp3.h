// Compact MPEG-1/2/2.5 Layer III decoder for AviPlayer. Self-contained, float
// (ESP32-S3 has a single precision FPU). NOTE: despite the file name this is NOT
// lieff/minimp3; it was written for this sketch and checked on a PC against
// FFmpeg. Constant tables are the ISO 11172-3 / 13818-3 ones.
// Not supported: free-format streams, Layer I / II.
#pragma once
#include <stdint.h>
#include <string.h>
#include <math.h>
#pragma GCC push_options
#pragma GCC optimize("O2")

struct Mp3Info {
  int rate, channels, kbps, samples, bytes;   // samples per channel, frame size
  int lsf, sri, mode, modeExt;                // lsf: MPEG-2 / 2.5
  bool crc;
};

struct Mp3Gr {
  int part23, bigValues, gain, sfc, blockType, mixed, preflag, scfscale, count1;
  int table[3], sbg[3], reg1, reg2;           // region ends, in spectral lines
};

struct Mp3Dec {
  uint8_t res[4096];                  // bit reservoir + this frame's main data
  int resLen;
  float xr[2][576], tmp[576];
  float overlap[2][576];
  float v[2][1024];
  int vpos[2];
  uint8_t sf[2][40], sfMax[2][40];    // scalefactors in spectral order
  int nz[2];                          // lines up to the last non-zero one
  int16_t is[576];
  int16_t pcm[1152 * 2];              // interleaved output
  // built once by mp3Init
  float pow43[8207], win[512], dct[32][16], imd36[18][18], imd12[12][6];
  float wlong[4][36], wshort[12], cs[8], ca[8];
  uint16_t hfast[15][256];            // (len << 8) | symbol, 0 = longer than 8 bits
  uint32_t hcode[1378];
  uint16_t hfirst[16];
};

static const uint8_t M3_HSYM[1378] = {
  17,1,16,0,34,2,18,33,32,17,1,16,0,34,2,18,33,32,16,17,1,0,51,35,
  50,49,19,3,48,34,18,33,2,32,17,1,16,0,51,3,35,50,48,19,49,34,2,18,
  33,32,1,17,16,0,85,69,84,83,53,68,37,82,21,81,5,52,80,67,51,36,66,20,
  65,64,4,35,50,3,19,49,48,34,18,33,2,32,17,1,16,0,85,84,69,83,53,68,
  37,82,5,21,81,52,67,80,51,36,66,20,65,4,64,35,50,19,49,3,48,34,2,32,
  18,33,17,1,16,0,85,69,53,83,84,5,68,37,82,21,81,52,67,80,4,36,66,51,
  64,20,65,35,50,19,49,3,48,34,2,18,33,32,17,1,16,0,119,103,118,87,117,102,
  71,116,86,101,55,115,70,85,84,99,39,114,100,7,112,98,69,53,6,83,68,23,113,54,
  38,37,82,21,81,52,67,22,97,96,5,80,36,66,51,4,20,65,64,35,50,3,19,49,
  48,34,18,33,2,32,17,1,16,0,119,103,118,117,102,71,116,87,85,86,101,55,115,70,
  69,84,53,83,39,114,100,7,113,23,112,54,99,96,68,37,82,5,21,98,38,6,22,97,
  81,52,80,67,51,36,66,20,65,4,64,35,50,19,49,3,48,34,33,18,2,32,17,1,
  16,0,119,103,118,87,117,102,71,116,101,86,55,115,85,39,114,70,100,23,113,7,112,54,
  99,69,84,68,6,5,38,98,97,22,96,53,83,37,82,21,81,52,67,80,4,36,66,20,
  51,65,35,50,64,3,48,19,49,34,18,33,2,32,0,17,1,16,254,252,253,237,255,239,
  223,238,207,222,191,251,206,220,175,233,236,221,250,205,190,235,159,249,234,189,219,143,248,204,
  174,158,142,127,126,247,218,173,188,203,246,111,232,95,157,217,245,231,172,187,79,244,202,230,
  243,63,141,216,47,242,110,156,15,201,94,171,125,215,78,200,214,62,185,155,170,31,241,240,
  186,229,228,140,109,227,226,46,14,30,225,224,93,213,124,199,77,139,184,212,154,169,108,198,
  61,211,123,45,210,29,183,92,197,153,122,195,167,151,75,209,13,208,138,168,76,196,107,182,
  60,44,194,91,181,137,28,193,152,12,192,180,106,166,121,59,179,136,90,43,165,105,164,120,
  135,148,119,118,178,27,177,11,176,150,74,58,163,89,149,42,162,26,161,10,104,160,134,73,
  147,57,88,133,103,41,146,87,117,56,131,102,71,116,86,101,115,25,145,9,144,72,132,114,
  70,100,40,130,24,55,39,23,113,85,7,112,54,99,69,84,38,98,53,129,8,128,22,97,
  6,96,83,68,37,82,5,21,81,52,67,80,36,66,51,20,65,4,64,35,50,19,49,3,
  48,34,18,33,2,32,17,1,16,0,255,239,254,223,238,253,207,252,222,237,191,251,206,236,
  221,175,250,190,235,205,220,159,249,234,189,219,143,248,204,158,233,127,247,173,218,188,111,174,
  15,203,246,142,232,95,157,245,126,231,172,202,187,217,141,79,244,63,243,216,230,47,242,110,
  240,31,241,156,201,94,171,186,229,125,215,78,228,140,200,62,109,214,227,155,185,46,170,226,
  30,225,14,224,93,213,124,199,77,139,212,184,154,169,108,198,61,211,210,45,13,29,123,183,
  209,92,208,197,138,168,76,196,107,182,153,12,60,195,122,167,166,192,11,194,44,91,181,28,
  137,152,193,75,180,106,59,121,179,151,136,43,90,178,165,27,177,176,105,150,74,164,120,135,
  58,163,89,149,42,162,26,161,10,160,104,134,73,148,57,147,119,9,88,133,41,103,118,146,
  145,25,144,72,132,87,117,56,131,102,71,40,130,24,129,116,8,128,86,101,55,115,70,39,
  114,100,23,85,113,7,112,54,99,69,84,38,98,22,6,96,53,97,83,68,37,82,21,81,
  5,80,52,67,36,66,51,65,20,4,35,50,64,3,19,49,48,34,18,33,2,32,17,1,
  16,0,239,254,223,253,207,252,191,251,175,250,159,249,248,143,127,247,111,246,255,95,245,79,
  244,243,240,63,206,236,221,222,233,234,217,238,237,235,190,205,220,219,174,204,173,218,126,172,
  202,201,125,94,189,242,47,15,31,241,158,188,203,142,232,157,231,187,141,216,110,230,156,171,
  186,229,215,78,228,140,200,62,109,214,155,185,170,225,212,184,169,123,183,208,227,14,224,93,
  213,124,199,77,139,154,108,198,61,92,197,13,138,168,153,76,182,122,60,91,137,28,192,152,
  121,226,46,30,211,45,210,209,59,151,136,29,196,107,195,167,44,194,181,193,12,75,180,106,
  166,179,90,165,43,178,27,177,11,176,105,150,74,164,120,135,163,58,89,42,149,104,161,134,
  119,148,73,87,103,162,26,10,160,57,147,88,133,41,146,118,9,25,145,144,72,132,117,56,
  131,102,40,130,71,116,24,129,128,8,86,55,115,101,70,39,114,100,85,7,23,113,112,54,
  99,69,84,38,98,22,97,6,96,83,53,68,37,82,81,21,5,52,67,80,36,66,51,20,
  65,4,64,35,50,19,49,3,48,34,18,33,2,32,17,1,16,0,239,254,223,253,207,252,
  191,251,250,175,159,249,248,143,127,247,111,246,95,245,79,244,63,243,47,242,241,31,240,15,
  238,222,237,206,236,221,190,235,205,220,174,234,189,219,204,158,233,173,218,188,203,142,232,157,
  217,126,231,172,255,202,187,141,216,14,224,13,230,110,156,201,94,186,229,171,125,215,228,140,
  200,78,46,62,109,214,227,155,185,170,226,30,225,93,213,124,199,77,139,184,212,154,169,108,
  198,61,211,45,210,29,123,183,209,92,197,138,168,153,76,196,107,182,208,12,60,195,122,167,
  44,194,91,181,28,137,152,193,75,192,11,59,176,10,26,180,106,166,121,151,160,9,144,179,
  136,43,90,178,165,27,177,105,150,164,74,120,135,58,163,89,149,42,162,161,104,134,119,73,
  148,57,147,88,133,41,103,118,146,25,145,72,132,87,117,56,131,102,40,130,24,71,116,129,
  8,128,86,101,23,7,112,115,55,39,114,70,100,85,113,54,99,69,84,38,98,22,97,6,
  96,53,83,68,37,82,21,5,80,81,52,67,36,66,51,20,65,4,64,35,50,19,49,3,
  48,34,18,33,2,32,17,1,16,0,
};
static const uint8_t M3_HLEN[1378] = {
  3,3,2,1,6,6,5,5,5,3,3,3,1,6,6,5,5,5,3,2,2,2,8,8,
  7,6,7,7,7,7,6,6,6,6,3,3,3,1,7,7,6,6,6,5,5,5,5,4,
  4,4,3,2,3,3,10,10,10,10,9,9,9,9,8,8,9,9,8,9,9,8,8,7,
  7,7,8,8,8,8,7,7,7,7,6,5,6,6,4,3,3,1,11,11,10,9,10,10,
  9,9,9,8,8,9,9,9,9,8,8,8,7,8,8,8,8,8,8,8,8,6,6,6,
  4,4,2,3,3,2,9,9,8,8,9,9,8,8,8,8,7,7,7,8,8,7,7,7,
  7,6,6,6,6,5,5,6,6,5,5,4,4,4,3,3,3,3,11,11,11,11,11,11,
  10,10,10,10,10,10,10,11,11,10,9,9,10,10,9,9,10,10,9,10,10,8,8,9,
  9,10,10,9,9,10,10,8,8,8,9,9,9,9,9,9,8,8,8,8,8,8,7,7,
  7,7,6,6,6,6,4,3,3,1,10,10,10,10,10,10,10,11,11,10,10,9,9,9,
  10,10,10,10,8,8,9,9,7,8,8,8,8,8,9,9,9,9,8,7,8,8,7,7,
  8,8,8,9,9,8,8,8,8,8,8,7,7,6,6,7,7,6,5,4,5,5,3,3,
  3,2,10,10,9,9,9,9,9,9,9,8,8,9,9,8,8,8,8,8,8,9,9,8,
  8,8,8,8,9,9,7,7,7,8,8,8,8,8,8,7,7,7,7,8,8,7,7,7,
  6,6,6,6,7,7,6,5,5,5,4,4,5,5,4,3,3,3,19,19,18,17,16,16,
  16,16,16,16,16,16,16,16,17,17,15,15,16,16,15,15,15,15,15,15,15,15,15,15,
  16,16,15,16,16,14,14,15,15,15,15,14,14,14,14,14,14,14,14,14,14,14,15,15,
  14,13,14,14,13,13,14,14,13,14,14,13,14,14,13,14,14,13,13,14,14,12,12,12,
  13,13,13,13,13,13,12,13,13,12,12,13,13,13,13,13,13,13,13,13,13,13,13,12,
  12,13,13,12,12,12,12,13,13,13,13,12,13,13,12,11,12,12,12,12,12,12,12,12,
  11,11,11,11,12,12,11,11,12,12,11,12,12,12,12,11,11,12,12,11,12,12,11,12,
  12,11,12,12,10,10,10,11,11,11,11,11,11,11,11,10,10,10,10,11,11,10,11,11,
  10,11,11,11,11,10,10,11,11,10,10,11,11,11,11,11,11,9,9,10,10,10,10,10,
  11,11,9,9,9,10,10,9,9,10,10,10,10,10,10,10,10,10,10,8,9,9,9,9,
  9,9,10,10,9,9,9,8,8,9,9,9,9,9,9,8,7,8,8,8,8,7,7,7,
  7,7,6,6,6,6,4,4,3,1,13,13,13,13,12,13,13,13,13,13,13,12,13,13,
  12,12,12,12,12,12,12,12,12,12,12,12,12,12,12,12,12,12,12,12,12,12,12,13,
  13,11,11,12,12,12,12,11,11,11,11,11,11,12,12,11,11,11,11,11,11,11,11,12,
  12,11,11,11,11,11,11,11,11,11,11,11,11,11,11,11,11,11,11,11,11,11,11,11,
  11,11,12,12,11,11,11,11,11,11,10,11,11,11,11,11,11,10,10,11,11,10,10,10,
  10,11,11,10,10,10,10,10,10,10,11,11,10,10,10,10,10,11,11,9,10,10,10,10,
  10,10,10,10,10,10,10,10,9,10,10,10,10,9,10,10,9,10,10,10,10,10,10,10,
  10,9,9,9,9,9,9,9,10,10,9,9,9,9,9,9,10,10,9,9,9,9,9,9,
  8,9,9,9,9,9,9,9,9,9,9,8,8,8,8,9,9,9,9,9,9,9,9,8,
  8,8,8,8,8,9,9,8,8,8,8,8,8,8,9,9,8,7,8,8,7,7,7,7,
  8,8,7,7,7,7,7,6,7,7,6,6,7,7,6,6,6,5,5,5,5,5,3,4,
  4,3,11,11,11,11,11,11,11,11,10,11,11,11,11,10,10,10,10,10,8,10,10,9,
  9,9,9,10,16,17,17,15,15,16,16,14,15,15,14,14,15,15,14,14,15,15,15,15,
  14,15,15,14,13,8,9,9,8,8,13,14,14,14,14,14,14,14,14,14,14,13,13,14,
  14,14,14,13,14,14,13,13,13,14,14,14,14,13,13,14,14,13,14,14,12,13,13,13,
  13,13,13,13,13,13,13,13,13,13,13,12,13,13,13,13,13,13,12,13,13,12,12,13,
  13,11,12,12,12,12,12,12,12,13,13,11,12,12,12,12,11,12,12,12,12,12,12,12,
  12,11,12,12,11,11,11,11,12,12,12,12,12,12,12,12,11,12,12,11,12,12,11,12,
  12,11,12,12,11,10,10,11,11,11,11,11,11,10,10,11,11,10,10,11,11,11,11,11,
  11,11,11,10,11,11,10,10,10,11,11,10,10,11,11,10,10,11,11,10,9,9,10,10,
  10,10,10,10,9,9,9,10,10,9,10,10,9,9,8,9,9,9,9,9,9,9,9,8,
  8,9,9,8,8,7,7,8,8,7,6,6,6,6,4,4,3,1,8,8,8,8,8,8,
  8,8,7,8,8,7,7,8,8,7,7,7,7,7,7,7,7,7,7,7,7,8,8,9,
  11,11,11,11,11,11,11,11,11,11,11,11,11,11,11,11,11,11,11,11,11,11,11,11,
  11,11,11,11,4,11,11,11,11,12,12,11,10,11,11,10,10,10,10,11,11,10,10,10,
  10,11,11,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,
  10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,11,11,10,10,10,10,
  10,10,10,10,10,10,10,10,10,11,11,10,11,11,10,9,10,10,10,10,11,11,10,9,
  9,10,10,9,10,10,10,10,9,9,10,10,9,9,9,9,9,9,9,9,9,9,9,9,
  9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,
  10,10,9,9,9,10,10,8,9,9,8,8,8,8,8,8,8,8,8,8,8,8,8,9,
  9,8,8,8,8,8,8,9,9,7,8,8,7,7,7,7,7,8,8,7,7,6,6,7,
  7,6,5,5,6,6,4,4,4,4,
};
static const int32_t M3_WIN[257] = {
  0,-1,-1,-1,-1,-1,-1,-2,-2,-2,-2,-3,
  -3,-4,-4,-5,-5,-6,-7,-7,-8,-9,-10,-11,
  -13,-14,-16,-17,-19,-21,-24,-26,-29,-31,-35,-38,
  -41,-45,-49,-53,-58,-63,-68,-73,-79,-85,-91,-97,
  -104,-111,-117,-125,-132,-139,-147,-154,-161,-169,-176,-183,
  -190,-196,-202,-208,213,218,222,225,227,228,228,227,
  224,221,215,208,200,189,177,163,146,127,106,83,
  57,29,-2,-36,-72,-111,-153,-197,-244,-294,-347,-401,
  -459,-519,-581,-645,-711,-779,-848,-919,-991,-1064,-1137,-1210,
  -1283,-1356,-1428,-1498,-1567,-1634,-1698,-1759,-1817,-1870,-1919,-1962,
  -2001,-2032,-2057,-2075,-2085,-2087,-2080,-2063,2037,2000,1952,1893,
  1822,1739,1644,1535,1414,1280,1131,970,794,605,402,185,
  -45,-288,-545,-814,-1095,-1388,-1692,-2006,-2330,-2663,-3004,-3351,
  -3705,-4063,-4425,-4788,-5153,-5517,-5879,-6237,-6589,-6935,-7271,-7597,
  -7910,-8209,-8491,-8755,-8998,-9219,-9416,-9585,-9727,-9838,-9916,-9959,
  -9966,-9935,-9863,-9750,-9592,-9389,-9139,-8840,-8492,-8092,-7640,-7134,
  6574,5959,5288,4561,3776,2935,2037,1082,70,-998,-2122,-3300,
  -4533,-5818,-7154,-8540,-9975,-11455,-12980,-14548,-16155,-17799,-19478,-21189,
  -22929,-24694,-26482,-28289,-30112,-31947,-33791,-35640,-37489,-39336,-41176,-43006,
  -44821,-46617,-48390,-50137,-51853,-53534,-55178,-56778,-58333,-59838,-61289,-62684,
  -64019,-65290,-66494,-67629,-68692,-69679,-70590,-71420,-72169,-72835,-73415,-73908,
  -74313,-74630,-74856,-74992,75038,
};
static const uint8_t M3_BL[198] = {
  4,4,4,4,4,4,6,6,8,8,10,12,16,20,24,28,34,42,50,54,76,158,
  4,4,4,4,4,4,6,6,6,8,10,12,16,18,22,28,34,40,46,54,54,192,
  4,4,4,4,4,4,6,6,8,10,12,16,20,24,30,38,46,56,68,84,102,26,
  6,6,6,6,6,6,8,10,12,14,16,20,24,28,32,38,46,52,60,68,58,54,
  6,6,6,6,6,6,8,10,12,14,16,18,22,26,32,38,46,54,62,70,76,36,
  6,6,6,6,6,6,8,10,12,14,16,20,24,28,32,38,46,52,60,68,58,54,
  6,6,6,6,6,6,8,10,12,14,16,20,24,28,32,38,46,52,60,68,58,54,
  6,6,6,6,6,6,8,10,12,14,16,20,24,28,32,38,46,52,60,68,58,54,
  12,12,12,12,12,12,16,20,24,28,32,40,48,56,64,76,90,2,2,2,2,2,
};
static const uint8_t M3_BS[117] = {
  4,4,4,4,6,8,10,12,14,18,22,30,56,
  4,4,4,4,6,6,10,12,14,16,20,26,66,
  4,4,4,4,6,8,12,16,20,26,34,42,12,
  4,4,4,6,6,8,10,14,18,26,32,42,18,
  4,4,4,6,8,10,12,14,18,24,32,44,12,
  4,4,4,6,8,10,12,14,18,24,30,40,18,
  4,4,4,6,8,10,12,14,18,24,30,40,18,
  4,4,4,6,8,10,12,14,18,24,30,40,18,
  8,8,8,12,16,20,24,28,36,2,2,2,26,
};
static const uint8_t M3_SLEN[2][16] = {{0,0,0,0,3,1,1,1,2,2,2,3,3,3,4,4},
                                       {0,1,2,3,0,1,2,3,1,2,3,1,2,3,2,3}};
static const uint8_t M3_PRE[22] = {0,0,0,0,0,0,0,0,0,0,0,1,1,1,1,2,2,3,3,3,2,0};
static const uint8_t M3_NSF[6][3][4] = {
    {{6,5,5,5},{9,9,9,9},{6,9,9,9}},     {{6,5,7,3},{9,9,12,6},{6,9,12,6}},
    {{11,10,0,0},{18,18,0,0},{15,18,0,0}}, {{7,7,7,0},{12,12,12,0},{6,15,12,0}},
    {{6,6,6,3},{12,9,9,6},{6,12,9,6}},   {{8,8,5,0},{15,12,9,0},{6,18,9,0}}};
static const uint16_t M3_HCOUNT[15] = {4,9,9,16,16,36,36,36,64,64,64,256,256,256,256};
static const uint8_t M3_QBITS[16] = {1,4,4,5,4,6,5,6,4,5,5,6,5,6,6,6};
static const uint8_t M3_QCODE[16] = {1,5,4,5,6,5,4,4,7,3,6,0,7,2,3,1};

// Parses a 4-byte frame header. false: not a Layer III header.
static bool mp3Header(const uint8_t *h, Mp3Info &f) {
  if (h[0] != 0xFF || (h[1] & 0xE0) != 0xE0) return false;
  const int ver = (h[1] >> 3) & 3, layer = (h[1] >> 1) & 3;
  const int br = h[2] >> 4, sr = (h[2] >> 2) & 3;
  if (ver == 1 || layer != 1 || br == 0 || br == 15 || sr == 3) return false;
  static const uint16_t k1[15] = {0,32,40,48,56,64,80,96,112,128,160,192,224,256,320};
  static const uint16_t k2[15] = {0,8,16,24,32,40,48,56,64,80,96,112,128,144,160};
  static const uint16_t hz[3] = {44100, 48000, 32000};
  f.lsf = ver != 3;
  f.rate = hz[sr] >> (ver == 3 ? 0 : ver == 2 ? 1 : 2);
  f.sri = sr + (ver == 3 ? 0 : ver == 2 ? 3 : 6);
  f.kbps = f.lsf ? k2[br] : k1[br];
  f.samples = f.lsf ? 576 : 1152;
  f.bytes = (f.lsf ? 72 : 144) * f.kbps * 1000 / f.rate + ((h[2] >> 1) & 1);
  f.mode = h[3] >> 6;
  f.modeExt = (h[3] >> 4) & 3;
  f.channels = f.mode == 3 ? 1 : 2;
  f.crc = !(h[1] & 1);
  return true;
}

// Forgets the reservoir and filter history (after a seek).
static void mp3Reset(Mp3Dec *d) {
  d->resLen = 0;
  memset(d->overlap, 0, sizeof(d->overlap));
  memset(d->v, 0, sizeof(d->v));
  d->vpos[0] = d->vpos[1] = 0;
}

static void mp3Init(Mp3Dec *d) {
  const float pi = 3.14159265358979f;
  for (int i = 0; i < 8207; i++) d->pow43[i] = powf((float)i, 4.0f / 3.0f);
  for (int i = 0; i <= 256; i++) {
    float w = M3_WIN[i] / 65536.0f;
    d->win[i & 511] = w;
    if (i & 63) w = -w;
    if (i) d->win[512 - i] = w;
  }
  for (int r = 0; r < 32; r++) {       // rows 0..15 and 33..48 of the matrix
    const int i = r < 16 ? r : r + 17;
    for (int k = 0; k < 16; k++) d->dct[r][k] = cosf((16 + i) * (2 * k + 1) * pi / 64);
  }
  for (int r = 0; r < 18; r++) {       // outputs 0..8 and 18..26 of 36
    const int i = r < 9 ? r : r + 9;
    for (int k = 0; k < 18; k++) d->imd36[r][k] = cosf(pi / 72 * (2 * i + 19) * (2 * k + 1));
  }
  for (int i = 0; i < 12; i++)
    for (int k = 0; k < 6; k++) d->imd12[i][k] = cosf(pi / 24 * (2 * i + 7) * (2 * k + 1));
  for (int i = 0; i < 36; i++) {
    const float l = sinf(pi / 36 * (i + 0.5f));
    d->wlong[0][i] = l;
    d->wlong[2][i] = 0;
    d->wlong[1][i] = i < 18 ? l : i < 24 ? 1 : i < 30 ? sinf(pi / 12 * (i - 18 + 0.5f)) : 0;
    d->wlong[3][i] = i < 6 ? 0 : i < 12 ? sinf(pi / 12 * (i - 6 + 0.5f)) : i < 18 ? 1 : l;
  }
  for (int i = 0; i < 12; i++) d->wshort[i] = sinf(pi / 12 * (i + 0.5f));
  static const float c[8] = {-0.6f,-0.535f,-0.33f,-0.185f,-0.095f,-0.041f,-0.0142f,-0.0037f};
  for (int i = 0; i < 8; i++) {
    d->cs[i] = 1 / sqrtf(1 + c[i] * c[i]);
    d->ca[i] = c[i] * d->cs[i];
  }
  // canonical Huffman codes, left aligned in 32 bits
  memset(d->hfast, 0, sizeof(d->hfast));
  int at = 0;
  for (int t = 0; t < 15; t++) {
    uint32_t code = 0;
    d->hfirst[t] = at;
    for (int n = 0; n < M3_HCOUNT[t]; n++, at++) {
      const int len = M3_HLEN[at];
      d->hcode[at] = code;
      if (len <= 8)
        for (int j = 0; j < (1 << (8 - len)); j++)
          d->hfast[t][(code >> 24) + j] = (len << 8) | M3_HSYM[at];
      code += 1u << (32 - len);
    }
  }
  d->hfirst[15] = at;
  mp3Reset(d);
}

// -------------------------------------------------------------------- bits
struct Mp3Bits { const uint8_t *p; int pos, len; };   // len and pos in bits

static inline uint32_t mp3Peek(const Mp3Bits &b) {   // next 32 bits
  const int i = b.pos >> 3, bytes = b.len >> 3, s = b.pos & 7;
  uint64_t v = 0;
  for (int k = 0; k < 5; k++) v = (v << 8) | (i + k < bytes ? b.p[i + k] : 0);
  return (uint32_t)(v >> (8 - s));
}
static inline uint32_t mp3Get(Mp3Bits &b, int n) {   // n <= 32
  if (!n) return 0;
  const uint32_t v = mp3Peek(b) >> (32 - n);
  b.pos += n;
  return v;
}

// --------------------------------------------------------------- side info
static bool mp3SideInfo(const Mp3Info &f, Mp3Bits &b, int &mainBegin, int scfsi[2],
                        Mp3Gr g[2][2]) {
  const int nch = f.channels;
  mainBegin = mp3Get(b, f.lsf ? 8 : 9);
  mp3Get(b, f.lsf ? (nch == 1 ? 1 : 2) : (nch == 1 ? 5 : 3));
  scfsi[0] = scfsi[1] = 0;
  if (!f.lsf)
    for (int c = 0; c < nch; c++) scfsi[c] = mp3Get(b, 4);
  for (int gr = 0; gr < (f.lsf ? 1 : 2); gr++) {
    for (int c = 0; c < nch; c++) {
      Mp3Gr &s = g[gr][c];
      s.part23 = mp3Get(b, 12);
      s.bigValues = mp3Get(b, 9);
      if (s.bigValues > 288) return false;
      s.gain = mp3Get(b, 8);
      s.sfc = mp3Get(b, f.lsf ? 9 : 4);
      int long1 = 0, long2 = 0;
      if (mp3Get(b, 1)) {                          // window switching
        s.blockType = mp3Get(b, 2);
        s.mixed = mp3Get(b, 1);
        if (!s.blockType) return false;
        s.table[0] = mp3Get(b, 5);
        s.table[1] = mp3Get(b, 5);
        s.table[2] = 0;
        for (int i = 0; i < 3; i++) s.sbg[i] = mp3Get(b, 3);
        long1 = s.blockType == 2 ? (f.sri == 8 ? 72 : 36)
                                 : f.sri <= 2 ? 36 : f.sri != 8 ? 54 : 108;
        long2 = 576;
      } else {
        s.blockType = s.mixed = 0;
        for (int i = 0; i < 3; i++) s.table[i] = mp3Get(b, 5);
        s.sbg[0] = s.sbg[1] = s.sbg[2] = 0;
        const int r0 = mp3Get(b, 4), r1 = mp3Get(b, 3);
        for (int i = 0; i < 22; i++) {
          if (i < r0 + 1) long1 += M3_BL[f.sri * 22 + i];
          if (i < r0 + r1 + 2) long2 += M3_BL[f.sri * 22 + i];
        }
      }
      s.reg1 = long1;
      s.reg2 = long2;
      s.preflag = f.lsf ? 0 : mp3Get(b, 1);
      s.scfscale = mp3Get(b, 1);
      s.count1 = mp3Get(b, 1);
    }
  }
  return true;
}

// ------------------------------------------------------------ scalefactors
static void mp3Scale(Mp3Dec *d, const Mp3Info &f, Mp3Bits &b, Mp3Gr &s, int c, int gr,
                     int scfsi) {
  uint8_t *sf = d->sf[c];
  const bool shortBlk = s.blockType == 2;
  if (!f.lsf) {
    const int n1 = M3_SLEN[0][s.sfc], n2 = M3_SLEN[1][s.sfc];
    if (shortBlk) {
      const int first = s.mixed ? 17 : 18;          // 8 long + 3x3, or 6x3
      int i = 0;
      for (; i < first; i++) sf[i] = mp3Get(b, n1);
      for (int j = 0; j < 18; j++) sf[i++] = mp3Get(b, n2);
      while (i < 40) sf[i++] = 0;
    } else {
      static const uint8_t end[5] = {0, 6, 11, 16, 21};
      for (int group = 0; group < 4; group++) {
        if (gr && (scfsi & (8 >> group))) continue;    // same as granule 0
        for (int i = end[group]; i < end[group + 1]; i++)
          sf[i] = mp3Get(b, group < 2 ? n1 : n2);
      }
      for (int i = 21; i < 40; i++) sf[i] = 0;
    }
    memset(d->sfMax[c], 7, 40);                     // intensity: 7 is "illegal"
    return;
  }
  const bool is = (f.mode == 1) && (f.modeExt & 1) && c == 1;
  int n[4] = {0, 0, 0, 0}, tbl, v = s.sfc;
  if (!is) {
    if (v < 400) { n[0] = (v >> 4) / 5; n[1] = (v >> 4) % 5; n[2] = (v & 15) >> 2; n[3] = v & 3; tbl = 0; }
    else if (v < 500) { v -= 400; n[0] = (v >> 2) / 5; n[1] = (v >> 2) % 5; n[2] = v & 3; tbl = 1; }
    else { v -= 500; n[0] = v / 3; n[1] = v % 3; tbl = 2; s.preflag = 1; }
  } else {
    v >>= 1;
    if (v < 180) { n[0] = v / 36; n[1] = (v % 36) / 6; n[2] = v % 6; tbl = 3; }
    else if (v < 244) { v -= 180; n[0] = (v & 63) >> 4; n[1] = (v & 15) >> 2; n[2] = v & 3; tbl = 4; }
    else { v -= 244; n[0] = v / 3; n[1] = v % 3; tbl = 5; }
  }
  const uint8_t *count = M3_NSF[tbl][shortBlk ? (s.mixed ? 2 : 1) : 0];
  int i = 0;
  for (int k = 0; k < 4; k++)
    for (int j = 0; j < count[k] && i < 40; j++, i++) {
      sf[i] = mp3Get(b, n[k]);
      d->sfMax[c][i] = (1 << n[k]) - 1;
    }
  for (; i < 40; i++) { sf[i] = 0; d->sfMax[c][i] = 0; }
}

// ----------------------------------------------------------------- huffman
static void mp3Huffman(Mp3Dec *d, Mp3Bits &b, const Mp3Gr &s, int end) {
  int16_t *is = d->is;
  int i = 0;
  const int big = s.bigValues * 2;
  while (i < big && b.pos < end) {
    const int sel = s.table[i < s.reg1 ? 0 : i < s.reg2 ? 1 : 2];
    int t, lin = 0;
    if (sel == 0 || sel == 4 || sel == 14) { is[i] = is[i + 1] = 0; i += 2; continue; }
    if (sel < 4) t = sel - 1;
    else if (sel < 14) t = sel - 2;
    else if (sel == 15) t = 12;
    else if (sel < 24) { static const uint8_t l[8] = {1,2,3,4,6,8,10,13}; t = 13; lin = l[sel - 16]; }
    else { static const uint8_t l[8] = {4,5,6,7,8,9,11,13}; t = 14; lin = l[sel - 24]; }
    const uint32_t bits = mp3Peek(b);
    uint16_t e = d->hfast[t][bits >> 24];
    if (!e) {                          // long code: last one not above `bits`
      int lo = d->hfirst[t], hi = d->hfirst[t + 1] - 1;
      while (lo < hi) {                // codes rise through the table
        const int mid = (lo + hi + 1) >> 1;
        if (d->hcode[mid] <= bits) lo = mid;
        else hi = mid - 1;
      }
      e = (M3_HLEN[lo] << 8) | M3_HSYM[lo];
    }
    b.pos += e >> 8;
    for (int k = 0; k < 2; k++) {
      int v = k ? e & 15 : (e >> 4) & 15;
      if (v) {
        if (v == 15 && lin) v += mp3Get(b, lin);
        if (mp3Get(b, 1)) v = -v;
      }
      is[i++] = v;
    }
  }
  while (i <= 572 && b.pos < end) {                // count1: quadruples
    int sym = 0;
    if (s.count1) {
      sym = 15 - (int)mp3Get(b, 4);
    } else {
      const uint32_t bits = mp3Peek(b);
      for (int q = 0; q < 16; q++)
        if ((bits >> (32 - M3_QBITS[q])) == M3_QCODE[q]) { sym = q; b.pos += M3_QBITS[q]; break; }
    }
    int16_t v[4];
    for (int k = 0; k < 4; k++) {
      v[k] = (sym >> (3 - k)) & 1;
      if (v[k] && mp3Get(b, 1)) v[k] = -1;
    }
    if (b.pos > end) break;                        // stuffing bits, not data
    for (int k = 0; k < 4; k++) is[i++] = v[k];
  }
  while (i > 0 && !is[i - 1]) i--;
  for (int k = i; k < 576; k++) is[k] = 0;
}

// ------------------------------------------------------------ requantizing
static inline float mp3Quarter(int e) {            // 2^(e/4)
  static const float f[4] = {1.0f, 1.18920712f, 1.41421356f, 1.68179283f};
  return ldexpf(f[e & 3], e >> 2);
}

static void mp3Requant(Mp3Dec *d, const Mp3Info &f, const Mp3Gr &s, int c) {
  float *xr = d->xr[c];
  const int16_t *is = d->is;
  const uint8_t *sf = d->sf[c];
  const int mult = s.scfscale ? 4 : 2, base = s.gain - 210;
  int i = 0, n = 0, last = 0;
  auto band = [&](int width, int e) {
    const float g = mp3Quarter(e);
    for (int k = 0; k < width && i < 576; k++, i++) {
      int v = is[i];
      if (!v) { xr[i] = 0; continue; }
      const int a = v < 0 ? -v : v;
      const float m = d->pow43[a > 8206 ? 8206 : a] * g;
      xr[i] = v < 0 ? -m : m;
      last = i + 1;
    }
  };
  if (s.blockType != 2) {
    for (int b = 0; b < 22; b++)
      band(M3_BL[f.sri * 22 + b], base - mult * (sf[b] + (s.preflag ? M3_PRE[b] : 0)));
  } else {
    int b = 0;
    if (s.mixed)
      for (; i < 36; b++, n++) band(M3_BL[f.sri * 22 + b], base - mult * sf[n]);
    for (int sfb = s.mixed ? 3 : 0; sfb < 13; sfb++)
      for (int w = 0; w < 3; w++, n++)
        band(M3_BS[f.sri * 13 + sfb], base - 8 * s.sbg[w] - mult * sf[n]);
  }
  while (i < 576) xr[i++] = 0;
  d->nz[c] = last;
}

// ------------------------------------------------------------------ stereo
static void mp3Stereo(Mp3Dec *d, const Mp3Info &f, const Mp3Gr &right) {
  const bool ms = f.modeExt & 2, ist = f.modeExt & 1;
  float *l = d->xr[0], *r = d->xr[1];
  bool done[576];
  memset(done, 0, sizeof(done));
  if (ist) {
    // the bands above the last non-zero one of the right channel
    struct Band { int16_t at, width; uint8_t sf, win; } bands[40];
    int nb = 0, at = 0, n = 0;
    if (right.blockType != 2 || right.mixed)
      for (int b = 0; b < 22 && !(right.blockType == 2 && at >= 36); b++) {
        bands[nb++] = {(int16_t)at, M3_BL[f.sri * 22 + b], (uint8_t)n++, 3};
        at += M3_BL[f.sri * 22 + b];
      }
    if (right.blockType == 2)
      for (int sfb = right.mixed ? 3 : 0; sfb < 13; sfb++)
        for (int w = 0; w < 3; w++) {
          bands[nb++] = {(int16_t)at, M3_BS[f.sri * 13 + sfb], (uint8_t)n++, (uint8_t)w};
          at += M3_BS[f.sri * 13 + sfb];
        }
    bool used[4] = {false, false, false, false};
    for (int k = nb - 1; k >= 0; k--) {
      const Band &q = bands[k];
      for (int i = q.at; i < q.at + q.width && i < 576; i++)
        if (r[i] != 0) used[q.win] = true;
      if (used[q.win] || (q.win == 3 && (used[0] || used[1] || used[2]))) continue;
      int p = q.sf;
      const int lastStep = q.win == 3 ? 1 : 3;     // top band borrows the one below
      if (k >= nb - lastStep) p = q.sf - lastStep;
      const int pos = d->sf[1][p];
      if (pos >= d->sfMax[1][p]) continue;          // ordinary stereo
      float kl, kr;
      if (!f.lsf) {
        const float a = pos * 3.14159265f / 12;
        kl = sinf(a) / (sinf(a) + cosf(a));
        kr = cosf(a) / (sinf(a) + cosf(a));
      } else {
        const int step = (right.sfc & 1) ? 2 : 1;
        kl = (pos & 1) ? mp3Quarter(-step * ((pos + 1) / 2)) : 1;
        kr = (pos & 1) ? 1 : mp3Quarter(-step * (pos / 2));
      }
      for (int i = q.at; i < q.at + q.width && i < 576; i++) {
        const float v = l[i];
        l[i] = v * kl;
        r[i] = v * kr;
        done[i] = true;
      }
    }
  }
  if (ms)
    for (int i = 0; i < 576; i++) {
      if (done[i]) continue;
      const float a = l[i], b = r[i];
      l[i] = (a + b) * 0.70710678f;
      r[i] = (a - b) * 0.70710678f;
    }
  const int top = ist ? 576 : (d->nz[0] > d->nz[1] ? d->nz[0] : d->nz[1]);
  d->nz[0] = d->nz[1] = top;
}

// ------------------------------------------------- reorder, alias, IMDCT
static void mp3Hybrid(Mp3Dec *d, const Mp3Info &f, const Mp3Gr &s, int c) {
  float *x = d->xr[c];
  int nz = d->nz[c];
  if (s.blockType == 2) {              // per band window order -> interleaved
    int at = s.mixed ? 36 : 0;
    const int start = at;
    for (int sfb = s.mixed ? 3 : 0; sfb < 13; sfb++) {
      const int w = M3_BS[f.sri * 13 + sfb];
      for (int k = 0; k < 3 && at + 3 * w <= 576; k++)
        for (int i = 0; i < w; i++) d->tmp[at + 3 * i + k] = x[at + k * w + i];
      at += 3 * w;
    }
    if (at > 576) at = 576;
    memcpy(x + start, d->tmp + start, (at - start) * sizeof(float));
    nz = 576;
  }
  const int edges = s.blockType == 2 ? (s.mixed ? 1 : 0) : 31;
  for (int sb = 1; sb <= edges; sb++) {
    if (sb * 18 - 8 >= nz) break;
    float *p = x + sb * 18;
    for (int i = 0; i < 8; i++) {
      const float a = p[-1 - i], b = p[i];
      p[-1 - i] = a * d->cs[i] - b * d->ca[i];
      p[i] = b * d->cs[i] + a * d->ca[i];
    }
  }
  if (nz < 576) nz += 8;               // the butterflies spread upwards
  for (int sb = 0; sb < 32; sb++) {
    float *in = x + sb * 18, *ov = d->overlap[c] + sb * 18;
    float out[36];
    const int type = (s.mixed && sb < 2) ? 0 : s.blockType;
    if (sb * 18 >= nz) {
      for (int i = 0; i < 18; i++) { in[i] = ov[i]; ov[i] = 0; }
    } else {
      if (type != 2) {
        for (int r = 0; r < 18; r++) {
          const float *m = d->imd36[r];
          float sum = 0;
          for (int k = 0; k < 18; k++) sum += in[k] * m[k];
          if (r < 9) { out[r] = sum; out[17 - r] = -sum; }
          else { out[r + 9] = sum; out[44 - r] = sum; }
        }
        for (int i = 0; i < 36; i++) out[i] *= d->wlong[type][i];
      } else {
        memset(out, 0, sizeof(out));
        for (int w = 0; w < 3; w++)
          for (int i = 0; i < 12; i++) {
            float sum = 0;
            for (int k = 0; k < 6; k++) sum += in[3 * k + w] * d->imd12[i][k];
            out[6 + 6 * w + i] += sum * d->wshort[i];
          }
      }
      for (int i = 0; i < 18; i++) { in[i] = out[i] + ov[i]; ov[i] = out[18 + i]; }
    }
    if (sb & 1)
      for (int i = 1; i < 18; i += 2) in[i] = -in[i];
  }
}

// ------------------------------------------------------ polyphase synthesis
static void mp3Synth(Mp3Dec *d, int c, int16_t *pcm, int stride) {
  float *v = d->v[c];
  for (int t = 0; t < 18; t++) {
    const int at = d->vpos[c] = (d->vpos[c] - 64) & 1023;
    float *n = v + at;                  // 64 new values, never wraps
    float sum[16], dif[16];
    for (int k = 0; k < 16; k++) {
      const float a = d->xr[c][k * 18 + t], b = d->xr[c][(31 - k) * 18 + t];
      sum[k] = a + b;
      dif[k] = a - b;
    }
    for (int r = 0; r < 32; r++) {
      const int i = r < 16 ? r : r + 17;
      const float *in = (i & 1) ? dif : sum, *m = d->dct[r];
      float acc = 0;
      for (int k = 0; k < 16; k++) acc += in[k] * m[k];
      n[i] = acc;
    }
    n[16] = 0;
    for (int i = 17; i <= 32; i++) n[i] = -n[32 - i];
    for (int i = 49; i < 64; i++) n[i] = n[96 - i];
    float o[32];
    memset(o, 0, sizeof(o));
    for (int i = 0; i < 8; i++) {
      const float *a = v + ((at + i * 128) & 1023), *b = v + ((at + i * 128 + 96) & 1023);
      const float *w = d->win + i * 64;
      for (int j = 0; j < 32; j++) o[j] += a[j] * w[j] + b[j] * w[32 + j];
    }
    for (int j = 0; j < 32; j++) {
      int q = (int)lrintf(o[j] * 32768.0f);
      if (q > 32767) q = 32767;
      else if (q < -32768) q = -32768;
      *pcm = q;
      pcm += stride;
    }
  }
}

// ------------------------------------------------------------------- frame
// `frame` holds one whole frame (f.bytes). Fills d->pcm with f.samples sample
// frames of f.channels. A frame that cannot be decoded (reservoir missing after
// a seek, damage) gives silence of the same length, so time stays right.
static void mp3Decode(Mp3Dec *d, const uint8_t *frame, const Mp3Info &f) {
  memset(d->pcm, 0, f.samples * f.channels * sizeof(int16_t));
  const int head = 4 + (f.crc ? 2 : 0);
  const int side = f.lsf ? (f.channels == 1 ? 9 : 17) : (f.channels == 1 ? 17 : 32);
  const int mainLen = f.bytes - head - side;
  if (mainLen < 0) return;
  Mp3Bits sb = {frame + head, 0, side * 8};
  Mp3Gr g[2][2];
  int mainBegin, scfsi[2];
  const bool good = mp3SideInfo(f, sb, mainBegin, scfsi, g);

  if (d->resLen > 511) {               // only this much can be referred to
    memmove(d->res, d->res + d->resLen - 511, 511);
    d->resLen = 511;
  }
  const int before = d->resLen;
  if (before + mainLen > (int)sizeof(d->res)) return;
  memcpy(d->res + before, frame + head + side, mainLen);
  d->resLen += mainLen;
  if (!good || mainBegin > before) return;

  Mp3Bits b = {d->res + before - mainBegin, 0, (mainBegin + mainLen) * 8};
  for (int gr = 0; gr < (f.lsf ? 1 : 2); gr++) {
    for (int c = 0; c < f.channels; c++) {
      Mp3Gr &s = g[gr][c];
      int end = b.pos + s.part23;
      if (end > b.len) return;
      mp3Scale(d, f, b, s, c, gr, scfsi[c]);
      mp3Huffman(d, b, s, end);
      mp3Requant(d, f, s, c);
      b.pos = end;
    }
    if (f.channels == 2 && f.mode == 1 && f.modeExt) mp3Stereo(d, f, g[gr][1]);
    for (int c = 0; c < f.channels; c++) {
      mp3Hybrid(d, f, g[gr][c], c);
      mp3Synth(d, c, d->pcm + gr * 576 * f.channels + c, f.channels);
    }
  }
}
#pragma GCC pop_options
