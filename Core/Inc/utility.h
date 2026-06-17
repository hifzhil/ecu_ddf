#include<stdint.h>
#include<stdbool.h>

#ifndef __UTILITY_DECLARED
#define __UTILITY_DECLARED

extern uint16_t dedaf_solve_injection_delay(
    struct table_cell *table_CELLS,
    unsigned int cell_count,
    float throttle,
    float rpm);

extern uint16_t hex2dec (uint16_t hexData[]);

extern uint16_t CharToDec(uint16_t c);

extern void dec2hex(int data, char *hex);

extern char DecToChar(int dec);
extern bool compare_2_char(char a[], char b[]);
extern bool find_pattern (char data[], char pattern1[]);
extern int find_table_size (char data[], char pattern1[], char pattern2[]);

#endif /* __UTILITY_DECLARED */
