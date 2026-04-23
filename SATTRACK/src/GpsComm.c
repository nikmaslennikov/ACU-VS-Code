#include "GpsComm.h"
#include "tle.h"
#include <stdio.h>
#include <windows.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <ctype.h>

extern bool goTrack;
extern double jul_epoch;;
bool gpsOpen = FALSE;
HANDLE hSerial;
char ch;
char line[256];
DWORD bytesRead;

double gps_lat = 0.0;
double gps_lon = 0.0;
char *fields[15];
char *loc_date ;
bool gps_valid = FALSE;
GpsData gpsDat;
GpsFusion fusion;



static double nmea_to_decimal(double val)
{
    int deg = (int)(val / 100);
    double minutes = val - deg * 100;
    return deg + minutes / 60.0;
}

static int parse_gprmc(const char *sentence, GpsData *out)
{
  // printf(">>> parse_gprmc CALLED with sentence: %s\n", sentence);
    if (!sentence || !out)
        return 0;

    if (strncmp(sentence, "$GPRMC", 6) != 0 &&
        strncmp(sentence, "$GNRMC", 6) != 0)
        return 0;

    char buf[128];
    strncpy(buf, sentence, sizeof(buf));
    buf[sizeof(buf)-1] = '\0';

    char *fields[20] = {0};
    int count = 0;

    char *tok = strtok(buf, ",");
    while (tok && count < 20) {
        fields[count++] = tok;
        tok = strtok(NULL, ",");
    }

    if (count < 10)
        return 0;

    GpsData d = {0};

    // Time hhmmss.sss
    if (fields[1] && strlen(fields[1]) >= 6) {
        char hh[3] = {fields[1][0], fields[1][1], 0};
        char mm[3] = {fields[1][2], fields[1][3], 0};
        char ss[16];
        strcpy(ss, fields[1] + 4);

        d.hour = atoi(hh);
        d.minute = atoi(mm);
        d.seconds = atof(ss);
    }

    // Status
    d.valid_gps = (fields[2] && fields[2][0] == 'A');

    // Latitude
    if (fields[3] && strlen(fields[3]) > 0)
        d.lat_deg = nmea_to_decimal(atof(fields[3]));
    if (fields[4] && fields[4][0] == 'S')
        d.lat_deg = -d.lat_deg;

    // Longitude
    if (fields[5] && strlen(fields[5]) > 0)
        d.lon_deg = nmea_to_decimal(atof(fields[5]));
    if (fields[6] && fields[6][0] == 'W')
        d.lon_deg = -d.lon_deg;

    // Speed
    if (fields[7])
        d.speed_knots = atof(fields[7]);

    // Course
    if (fields[8])
        d.course_deg = atof(fields[8]);

    // Date ddmmyy
    if (fields[9] && strlen(fields[9]) == 6 &&
        isdigit((unsigned char)fields[9][0]) &&
        isdigit((unsigned char)fields[9][1]) &&
        isdigit((unsigned char)fields[9][2]) &&
        isdigit((unsigned char)fields[9][3]) &&
        isdigit((unsigned char)fields[9][4]) &&
        isdigit((unsigned char)fields[9][5])) {

        int dd = (fields[9][0]-'0')*10 + (fields[9][1]-'0');
        int mm = (fields[9][2]-'0')*10 + (fields[9][3]-'0');
        int yy = (fields[9][4]-'0')*10 + (fields[9][5]-'0');

        d.day = dd;
        d.month = mm;
        d.year = 2000 + yy;
    }

    if (d.year < 1980 || d.month < 1 || d.month > 12 || d.day < 1 || d.day > 31)
        return 0;

    *out = d;
    return d.valid_gps;
}

static int parse_gpgga(const char *sentence, double *lat, double *lon, double *alt_m)
{
    //  printf(">>> parse_gpgga CALLED with sentence: %s\n", sentence);
    if (!sentence)
        return 0;

    if (strncmp(sentence, "$GPGGA", 6) != 0 &&
        strncmp(sentence, "$GNGGA", 6) != 0)
        return 0;

    char buf[128];
    strncpy(buf, sentence, sizeof(buf));
    buf[sizeof(buf)-1] = '\0';

    char *fields[20] = {0};
    int count = 0;

    char *tok = strtok(buf, ",");
    while (tok && count < 20) {
        fields[count++] = tok;
        tok = strtok(NULL, ",");
    }

    if (count < 10)
        return 0;

    double lat_deg = 0.0, lon_deg = 0.0, alt = 0.0;

    // Latitude
    if (fields[2] && strlen(fields[2]) > 0) {
        double raw = atof(fields[2]);
        int deg = (int)(raw / 100);
        double min = raw - deg * 100;
        lat_deg = deg + min / 60.0;
        if (fields[3] && fields[3][0] == 'S')
            lat_deg = -lat_deg;
    }

    // Longitude
    if (fields[4] && strlen(fields[4]) > 0) {
        double raw = atof(fields[4]);
        int deg = (int)(raw / 100);
        double min = raw - deg * 100;
        lon_deg = deg + min / 60.0;
        if (fields[5] && fields[5][0] == 'W')
            lon_deg = -lon_deg;
    }

    // Altitude (field 9, meters)
    if (fields[9] && strlen(fields[9]) > 0)
        alt = atof(fields[9]);

    *lat = lat_deg;
    *lon = lon_deg;
    *alt_m = alt;

    return 1;
}

void gps_fusion_init(GpsFusion *fusion)
{
    memset(fusion, 0, sizeof(*fusion));
}

void gps_fusion_update(GpsFusion *fusion, const char *sentence)
 {
    if (!fusion || !sentence) return;
    GpsData rmc; 
    double lat, lon, alt;
    if (parse_gprmc(sentence, &rmc))
    {
    fusion->year = rmc.year;
    fusion->month = rmc.month;
    fusion->day = rmc.day;
    fusion->hour = rmc.hour; 
    fusion->minute = rmc.minute;
    fusion->seconds = rmc.seconds;
    fusion->has_rmc_time = true;
    fusion->valid_fix = rmc.valid_gps;
    } 
    if (parse_gpgga(sentence, &lat, &lon, &alt))
    {
    fusion->lat_deg = lat;
    fusion->lon_deg = lon;
    fusion->alt_m = alt; 
    fusion->has_gga_position = true; 
    } 
   if (fusion->has_rmc_time) 
   { 
    double hour_utc = fusion->hour + fusion->minute / 60.0 + fusion->seconds / 3600.0; 
    fusion->last_jd_utc = julian_date_utc( fusion->year, fusion->month, fusion->day, hour_utc );
    }
    // printf(">>> julian_date_utc = %.6f\n",  fusion->last_jd_utc);
}

double julian_date_utc(int year, int month, int day, double hour)
    {
        if (month <= 2) {
            year -= 1;
            month += 12;
        }

        int A = year / 100;
        int B = 2 - A + A / 4;
      //  printf(">>> julian_date_utc CALLED: %d-%d-%d %.6f\n", year, month, day, hour);

        return floor(365.25 * (year + 4716)) + floor(30.6001 * (month + 1))+ day + B - 1524.5 + hour / 24.0;
}





HANDLE init_serial_port(const char *port_name) {
    HANDLE hSerial;
    DCB dcbSerialParams = {0};
    COMMTIMEOUTS timeouts = {0};

    hSerial = CreateFileA(port_name, GENERIC_READ | GENERIC_WRITE, 0, NULL,
                          OPEN_EXISTING, 0, NULL);
    if (hSerial == INVALID_HANDLE_VALUE) {
        printf("Error opening serial port %s\n", port_name);
     //   return INVALID_HANDLE_VALUE;
    }

    dcbSerialParams.DCBlength = sizeof(dcbSerialParams);
    if (!GetCommState(hSerial, &dcbSerialParams)) {
        printf("Error getting serial parameters\n");
        CloseHandle(hSerial);
       // return INVALID_HANDLE_VALUE;
    }

    dcbSerialParams.BaudRate = CBR_9600;
    dcbSerialParams.ByteSize = 8;
    dcbSerialParams.StopBits = ONESTOPBIT;
    dcbSerialParams.Parity   = NOPARITY;
    if (!SetCommState(hSerial, &dcbSerialParams)) {
        printf("Error setting serial parameters\n");
        CloseHandle(hSerial);
      //  return INVALID_HANDLE_VALUE;
    }

    timeouts.ReadIntervalTimeout = 50;
    timeouts.ReadTotalTimeoutConstant = 50;
    timeouts.ReadTotalTimeoutMultiplier = 10;
    SetCommTimeouts(hSerial, &timeouts);

    printf("Serial port %s initialized.\n", port_name);
    return hSerial;
}


// Convert NMEA-style degrees+minutes to decimal degrees
double convertToDecimal(const char *value, char direction) {
    if (strlen(value) < 4) return 0.0;
    double deg, min;
    if (direction == 'N' || direction == 'S') {
        sscanf(value, "%2lf%lf", &deg, &min);
    } else {
        sscanf(value, "%3lf%lf", &deg, &min);
    }
    double dec = deg + (min / 60.0);
    if (direction == 'S' || direction == 'W')
        dec *= -1;
    return dec;
}
bool openSerialPort(const char *portName, HANDLE *hSerial) {
    *hSerial = CreateFile(portName,
        GENERIC_READ | GENERIC_WRITE,
        0,
        NULL,
        OPEN_EXISTING,
        0,
        NULL
    );

    if (*hSerial == INVALID_HANDLE_VALUE) {
        fprintf(stderr, "Error opening serial port %s\n", portName);
        return false;
    }

    DCB dcbSerialParams = {0};
    dcbSerialParams.DCBlength = sizeof(dcbSerialParams);
    GetCommState(*hSerial, &dcbSerialParams);
    dcbSerialParams.BaudRate = CBR_9600;
    dcbSerialParams.ByteSize = 8;
    dcbSerialParams.StopBits = ONESTOPBIT;
    dcbSerialParams.Parity = NOPARITY;
    SetCommState(*hSerial, &dcbSerialParams);
   
    COMMTIMEOUTS timeouts = {
    .ReadIntervalTimeout = 1,
    .ReadTotalTimeoutConstant = 1,
    .ReadTotalTimeoutMultiplier = 1
    };
    SetCommTimeouts(*hSerial, &timeouts);

    return true;
}

void closeSerialPort(HANDLE hSerial) {
    CloseHandle(hSerial);
}

bool writeSerial(HANDLE hSerial, const char *data) {
    DWORD bytesWritten;
    return WriteFile(hSerial, data, strlen(data), &bytesWritten, NULL);
}

bool readGPS(HANDLE hSerial)
 {
    DWORD bytesRead;
    char ch;
    char line[256];
    int index = 0; 

        while(ReadFile(hSerial, &ch, 1, &bytesRead, NULL) && bytesRead > 0)
        {
          // printf("Reading\n");
            if (ch == '\n')
             {  // end of line
                line[index] = '\0';
                index = 0;
                gps_fusion_update(&fusion, line);
               // printf("Reading: %s\n", line);
            } else if (index < sizeof(line) - 1) {
                line[index++] = ch;
            }
        }


}//end of function





