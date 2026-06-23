// shell_port.h
#ifndef __SHELL_PORT_H
#define __SHELL_PORT_H

#include "shell.h"

signed short shellWrite(char *data, unsigned short len);
signed short shellRead(char *data, unsigned short len);
void shellPortInit(void);

#endif