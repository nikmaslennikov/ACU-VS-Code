/******************************************************************************
FILE NAME:     main.c
DESCRIPTION:


NOTES:
    11/01/2025 - Nikolay Maslennikov
COPYRIGHT
    This Software is protected by copyright and other intellectual property
    laws and treaties.  Unauthorized use, reproduction, distribution, or
    display to individuals which are not employed by ESA-Y is prohibited.
    As such, ESA-Y reserves all rights not expressly granted to you in
    writing.

    You may not modify or prepare derivative works of this Software in
    whole or in part for personal or public use. You may not publish or
    disclose the results of any benchmarking of the Software to any third
    party.
*******************************************************************************/
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <winsock2.h>
#include <stdint.h>
#include <windows.h>
#include "ethernet.h"  
#include "GpsComm.h" 
#include "tle.h" 


#pragma comment(lib, "ws2_32.lib")

#define SERIAL_PORT "COM2"
extern bool goTrack;
extern GpsData gpsDat;


int main()
{
    HANDLE hSerial = init_serial_port(SERIAL_PORT);
    if (hSerial == INVALID_HANDLE_VALUE)
        return 1;

    SOCKET server_socket = init_tcp_server(TCP_PORT);
    if (server_socket == INVALID_SOCKET) {
        CloseHandle(hSerial);
        return 1;
    }

    SOCKET client_socket = INVALID_SOCKET;
    char serial_buf[BUF_SIZE];
    char tcp_buf[BUF_SIZE];
    DWORD bytes_read, total_ser_read = 0, total_tcp_read = 0;
    int tcp_state = CMD_NONE;

    while (1) {
        fd_set readfds;
        FD_ZERO(&readfds);

        // Monitor serial by polling
        FD_SET(server_socket, &readfds);
        if (client_socket != INVALID_SOCKET)FD_SET(client_socket, &readfds);

        struct timeval tv;
        tv.tv_sec = 0;
        tv.tv_usec = 100000; // 100ms loop

        SOCKET max_fd = server_socket;
        if (client_socket > max_fd) max_fd = client_socket;

        select(0, &readfds, NULL, NULL, &tv);

        // --- Non-blocking accept new client ---
        if (FD_ISSET(server_socket, &readfds)) {
            struct sockaddr_in client_addr;
            int addrlen = sizeof(client_addr);
            SOCKET new_client = accept(server_socket, (struct sockaddr *)&client_addr, &addrlen);
            if (new_client != INVALID_SOCKET) {
                printf("TCP client connected.\n");
                // make new client non-blocking
                u_long mode = 1;
                ioctlsocket(new_client, FIONBIO, &mode);
                client_socket = new_client;
            }
            else{
                int err = WSAGetLastError();
                if (err != WSAEWOULDBLOCK) {
                    printf("Accept error: %d\n", err);
                }
            }
        }



        // --- Read from TCP client (if connected) ---
        if (client_socket != INVALID_SOCKET && FD_ISSET(client_socket, &readfds)) {
            int recv_len = recv(client_socket, &tcp_buf[total_tcp_read], sizeof(tcp_buf) - total_tcp_read, 0);
            if (recv_len > 0) {
                total_tcp_read += recv_len;
                int ret = DoAllTcpCommands(tcp_buf, &total_tcp_read, &tcp_state);
                if (ret < 0) {
                    closesocket(client_socket);
                    client_socket = INVALID_SOCKET;
                     printf("return on DoAllTcpCommands is < 0.\n");
                }
            } else if (recv_len == 0) {
                printf("TCP client disconnected.\n");
                closesocket(client_socket);
                client_socket = INVALID_SOCKET;
            } else {
                int err = WSAGetLastError();
                if (err != WSAEWOULDBLOCK) {
                    printf("Recv error: %d\n", err);
                    closesocket(client_socket);
                    client_socket = INVALID_SOCKET;
                }
            }
        }

        readGPS(hSerial);
        double az, el;
      //  solar_position(gpsDat.lat_deg,gpsDat.lon_deg, gpsDat.year, gpsDat.month, gpsDat.day, gpsDat.hour + gpsDat.minute/ 60.0 + gpsDat.seconds / 3600.0, &az, &el);
       // printf("Solar Azimuth: %.2f°, Elevation: %.2f°\n", az, el);
         if(goTrack)TLE_TRACKING();
        

    }

    CloseHandle(hSerial);
    if (client_socket != INVALID_SOCKET) closesocket(client_socket);
    closesocket(server_socket);
    WSACleanup();
    return 0;
}
