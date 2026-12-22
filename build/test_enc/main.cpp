#include <windows.h>
#include <cstdio>
int wmain() {
    const wchar_t* t = L"迷你三维展厅";
    printf("WCHAR bytes: ");
    const unsigned char* p = (const unsigned char*)t;
    for (int i=0; i<18; ++i) printf("%02X ", p[i]);
    printf("\nSetWindowTextW test...\n");
    return 0;
}
