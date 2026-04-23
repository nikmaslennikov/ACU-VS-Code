#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <winsock2.h>
#include <stdint.h>

#include "ethernet.h"
#include "tle.h"

#pragma comment(lib, "ws2_32.lib")

UCHAR tcpBuff[512];
extern bool goTrack;

int tcpConnected = 0;
extern int stateMachine;
int client_len, recv_size;
char tcpInBuf[BUFFER_SIZE];
UCHAR tcpOutBuf[BUFFER_SIZE];
WSADATA wsa;
SOCKET server_socket, client_socket;
struct sockaddr_in server, client;
int c;
char *id, *name = NULL, *line1 = NULL, *line2 = NULL;
 u_long mode = 1;

static const int HDR_LEN = sizeof(struct TcpCommand);

char * findNth(char * str, int len, char ch, int n) {
    int count = 0;
    for (int i = 0; i < len; i++) {
        if (str[i] == ch) {
            count++;
            if (count == n) {
                return &str[i];
            }
        }
    }
    return NULL;
}


 int DoAllTcpCommands(char *read_buf, DWORD *read_offset, int *tcp_state)
{
    DWORD remaining = *read_offset;
    char *buf = read_buf;

    while (1)
    {
        // Not enough data for even the smallest header
        if (remaining < 3)
            break;

        // --- STATE: Looking for command type ---
        if (*tcp_state == CMD_NONE)
        {
            // Check for TLE
            if (remaining >= 3 &&
                buf[0] == 'T' && 
                buf[1] == 'L' && 
                buf[2] == 'E')
            {
                *tcp_state = CMD_TLE;
                buf += 3;
                remaining -= 3;
                //   printf("read_buf: %s\n", read_buf);
                continue;
            }

            // Check for CMD
            if (remaining >= 3 &&
                buf[0] == CMD_MAGIC_0 &&
                buf[1] == CMD_MAGIC_1 &&
                buf[2] == CMD_MAGIC_2)
            {
                *tcp_state = CMD_ESA;
                buf += 3;
                remaining -= 3;
                continue;
            }

            // Unknown header → shift by 1 byte
            memmove(buf, buf + 1, remaining - 1);
            remaining -= 1;
            continue;
        }

        // --- STATE: TLE message ---
        if (*tcp_state == CMD_TLE)
        {
            char *end = findNth(buf, remaining, ',', 4);
            if (!end)
                break; // need more data

            *end = '\0';
            int msg_len = (end - buf) + 1;

          //  printf("GOT TLE: %s\n", buf);
            parseTleData(buf);

            buf += msg_len;
            remaining -= msg_len;
            *tcp_state = CMD_NONE;
            continue;
        }

        // --- STATE: ESA (CMD) message ---
        if (*tcp_state == CMD_ESA)
        {
            // Need full CMD header
            if (remaining < CMD_HDR_LEN)
                break;

            uint8_t id  = buf[0];
            uint8_t len = buf[1];

            // Need full payload
            if (remaining < CMD_HDR_LEN + len)
                break;

            printf("GOT CMD: id=%02X len=%u\n", id, len);

            // Process payload
          //  process_message(id, buf + CMD_HDR_LEN, len);

            buf += CMD_HDR_LEN + len;
            remaining -= CMD_HDR_LEN + len;
            *tcp_state = CMD_NONE;
            continue;
        }
    }

    // Shift leftover bytes to the front
    memmove(read_buf, buf, remaining);
    *read_offset = remaining;

    return 0;
}

SOCKET init_tcp_server(int port) {
    WSADATA wsa;
    SOCKET server_socket;
    struct sockaddr_in server_addr;

    WSAStartup(MAKEWORD(2,2), &wsa);

    server_socket = socket(AF_INET, SOCK_STREAM, 0);
    if (server_socket == INVALID_SOCKET) {
        printf("Could not create socket: %d\n", WSAGetLastError());
        return INVALID_SOCKET;
    }

    server_addr.sin_family = AF_INET;
    server_addr.sin_addr.s_addr = INADDR_ANY;
    server_addr.sin_port = htons(port);

    if (bind(server_socket, (struct sockaddr *)&server_addr, sizeof(server_addr)) == SOCKET_ERROR) {
        printf("Bind failed: %d\n", WSAGetLastError());
        closesocket(server_socket);
        return INVALID_SOCKET;
    }

    listen(server_socket, 1);

    // Make listening socket non-blocking
    u_long mode = 1;
    ioctlsocket(server_socket, FIONBIO, &mode);

    printf("TCP server listening on port %d (non-blocking accept)...\n", port);
    return server_socket;
} 


void parseTleData(char *data)
{
                    // Replace commas with newlines
                for (int i = 0; data[i] != '\0'; i++)
                {
                    if (data[i] == ',')
                     {
                        data[i] = '\n';
                     }
                }
                // Split into lines
                char *line = strtok(data, "\r\n");
                int count = 0;
                while (line != NULL)
                {
                    if (strlen(line) > 0)
                    {  // Skip empty lines
                       // if (count == 0) id = line;
                       if (count == 0) name = line;
                        else if (count == 1) line1 = line;
                        else if (count == 2) line2 = line;
                        count++;
                    }
                    line = strtok(NULL, "\r\n");
                }
                getTleData(name , line1, line2);
}

void checkEthData(char *data, int numOfBytes)
{
    UINT8 cmd[256];
           if(strncmp(data, "TLE", 3) == 0) 
            {
             // printf("TLE: %s\n", data);
              parseTleData(data);
            }
            else
            {
                int i = 0;
                 for(i=0; i <= numOfBytes-1; i++)
                 {
                    tcpBuff[i] = (UCHAR)tcpInBuf[i];
                 }
                   if(tcpBuff[0] != 0xA1)
                   {
                        int cnt = 0;
                        printf("ID: %X, CMD: ", tcpBuff[0]);
                        for(cnt = 0; cnt <= numOfBytes-1; cnt++)
                        {
                            printf("%X", tcpBuff[cnt]);
                        }
                        printf("\n");
                  } 

                  if(tcpBuff[0] == 0xA2)goTrack = FALSE;

                    tcpOutBuf[0] = 0xA1;
                    tcpOutBuf[1] = 5;
                    tcpOutBuf[2] = 6;
                    tcpOutBuf[3] = 7;
                    tcpOutBuf[4] = 8;
                    tcpOutBuf[5] = 9;

                int sentBytes = send(client_socket , tcpOutBuf, 6,0); //strlen(data), 0);
                if (sentBytes == SOCKET_ERROR)
                   {
                     int err = WSAGetLastError();
                     printf("send() failed: %d\n", err);
                   } 


           }                   
}


int tcpInit(void)
{
       printf("Initializing Winsock...\n");
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        printf("WSAStartup failed: %d\n", WSAGetLastError());
        return 1;
    }

    // Create socket
    if ((server_socket = socket(AF_INET, SOCK_STREAM, 0)) == INVALID_SOCKET) {
        printf("Socket creation failed: %d\n", WSAGetLastError());
        WSACleanup();
        return 1;
    }

    // Prepare sockaddr_in structure
    server.sin_family = AF_INET;
    server.sin_addr.s_addr = INADDR_ANY;
    server.sin_port = htons(TCP_PORT);

    // Bind
    if (bind(server_socket, (struct sockaddr *)&server, sizeof(server)) == SOCKET_ERROR) {
        printf("Bind failed: %d\n", WSAGetLastError());
        closesocket(server_socket);
        WSACleanup();
        return 1;
    }

    // Listen for incoming connections
    listen(server_socket, 3);
    printf("Listening for incoming connections on port %d...\n", TCP_PORT);

    // Accept connection from client
    client_len = sizeof(struct sockaddr_in);
    client_socket  = accept(server_socket, (struct sockaddr *)&client, &client_len);
   // ioctlsocket(client_socket , FIONBIO, &mode);// NON-BLOCKING
    if (client_socket == INVALID_SOCKET) {
        printf("Accept failed: %d\n", WSAGetLastError());
        closesocket(server_socket);
        WSACleanup();
        return 1;
    }

    printf("Client connected from %s:%d\n",
           inet_ntoa(client.sin_addr), ntohs(client.sin_port));
           tcpConnected = 1;

}
void taskTCP(void)
{
    if (!tcpConnected)tcpInit();
    else tcpRun();
    Sleep(10);  // Sleep for 10 milliseconds  //end of 10 ms timer interval
    //stateMachine = 0;
}

int tcpRun(void)
{
    unsigned char u_buf[512];
    int i =0;
    // Receive data from client
    if ((recv_size = recv(client_socket, tcpInBuf, BUFFER_SIZE - 1, 0)) > 0)
    {
        //printf("Client sent something\n");
        tcpInBuf[recv_size] = '\0';
        checkEthData(tcpInBuf, recv_size);
    }
    else //Client disconnected, close the sockets
    {
        tcpConnected = 0;
        closesocket(client_socket);
        closesocket(server_socket);
        WSACleanup();
        printf("Client disconnected\n");
    }

}