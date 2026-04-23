#ifndef GPSCOMM_H
#define GPSCOMM_H

#include <windows.h>
#include <stdbool.h>

typedef struct {
    int valid_fix;

    // Time from RMC
    int year, month, day;
    int hour, minute;
    double seconds;
    bool has_rmc_time;

    // Position from GGA
    double lat_deg;
    double lon_deg;
    double alt_m;
    bool has_gga_position;

    // Last computed JD(UTC)
    double last_jd_utc;
} GpsFusion;

typedef struct {
    int valid_gps;
    int hour, minute;
    double seconds;
    double lat_deg;
    double lon_deg;
    double speed_knots;
    double course_deg;
    int day, month, year;
} GpsData;

// Core API
void gps_fusion_init(GpsFusion *fusion);
void gps_fusion_update(GpsFusion *fusion, const char *sentence);

// Helpers you already have / can reuse
double julian_date_utc(int year, int month, int day, double hour);

int parse_gpsData(const char *sentence, GpsData *data);
HANDLE init_serial_port(const char *port_name);
void initGPS(void);
bool openSerialPort(const char *portName, HANDLE *hSerial);
void closeSerialPort(HANDLE hSerial);
bool writeSerial(HANDLE hSerial, const char *data);
void readGPSdata(HANDLE hSerial);
bool readGPS(HANDLE hSerial);
void runGPS(void);

#endif