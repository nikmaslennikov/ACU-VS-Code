#ifndef ETHERNET_H
#define ETHERNET_H

#include <windows.h>
#include <stdbool.h>

#define TCP_PORT 8081
#define BUF_SIZE 1024
#define BUFFER_SIZE 512
#define CMD_MAGIC_0 'C'
#define CMD_MAGIC_1 'M'
#define CMD_MAGIC_2 'D'
#define CMD_NONE 0
#define CMD_TLE  1
#define CMD_ESA 2

#define CMD_HDR_LEN 5   // 3 magic + 1 id + 1 len

struct TcpCommand
{
    // first 2 fields are 2-byte header
    UINT8 magic[3]; // New protocol expects every command to start with 'TLE' or 'CMD'
    UINT8 id;
    UINT8 len;
    char  cmd[];
};
char * findNth(char * str, int len, char ch, int n);
 int DoAllTcpCommands(char *read_buf, DWORD *read_offset, int *tcp_state);
SOCKET init_tcp_server(int port);
void taskTCP(void);
int tcpInit(void);
int tcpRun(void);
void checkEthData(char *data, int numOfBytes);
void parseTleData(char *data);

#endif