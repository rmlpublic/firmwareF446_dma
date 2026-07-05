#ifndef _RMLLIB_H
#define _RMLLIB_H

#include "sys.h"
#include <stdarg.h>

int8_t logLevel = 0;

// 封装的串口调试打印函数
void Debug_Log(const char *format, ...)
{
	if (logLevel <= 0)
		return; // 调试打印开关。

	char buffer[1024]; // 定义一个足够大的缓冲区，可根据实际需求调整大小
	va_list args;	   // 定义可变参数列表

	// 1. 初始化可变参数列表，使其指向第一个可选参数
	va_start(args, format);

	// 2. 将格式化后的字符串写入缓冲区
	// 使用 vsnprintf 代替 vsprintf 可以防止缓冲区溢出，更加安全
	vsnprintf(buffer, sizeof(buffer), format, args);

	// 3. 结束可变参数列表的获取
	va_end(args);

	// 4. 将缓冲区的内容通过串口发送出去
	Uart4send((uint8_t *)buffer, strlen(buffer)); // Rs485送出
}

#endif //_RMLLIB_H