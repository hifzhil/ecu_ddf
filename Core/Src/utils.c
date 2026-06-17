#include <utility.h>

uint16_t hex2dec (uint16_t hexData[])
{
	uint8_t cnt = 3;
	uint16_t decimalNumber = 0;
	for (int i = 0; i < 4; i++)
	{
		hexData[i] = CharToDec(hexData[i]);
		decimalNumber = decimalNumber + (hexData[i])*pow(16, cnt);
		cnt--;
	}
	return decimalNumber;
}

uint16_t CharToDec(uint16_t c)
{
	if(c>='0' && c<='9') return c-'0';
	if(c>='a' && c<='f') return c-'a'+10;
	if(c>='A' && c<='F') return c-'A'+10;
	return 0;
}


void dec2hex(int data, char *hex) {
    int cnt = 3;
    for (int i = 0; i < 4; i++) {
        hex[i] = DecToChar(data / (int)pow(16, cnt));
        data %= (int)pow(16, cnt);
        cnt--;
    }
}

char DecToChar(int dec) {
    if (dec < 10) return dec + '0';
    else return dec + 'A' - 10;
}

bool compare_2_char(char a[], char b[])
{
    for(int i = 0; b[i] != '\0'; i++)
    {
        if(a[i]!=b[i])
        {
            return 0;
        }
    }
    return 1;
}


int find_table_size (char data[], char pattern1[], char pattern2[])
{
	char buff_check[4];
    int check_index = 0;
    bool pattern1_found_ = false;
    bool pattern2_found_ = false;
    int i_for_pattern_1_ = 0;
    int i_for_pattern_2_ = 0;

    for(int i = 0; i < 3856; i++)
    {
        buff_check[check_index] = data[i];
        if (check_index == 3)
        {
            if (compare_2_char(buff_check, pattern1) && !pattern1_found_)
            {
                i_for_pattern_1_ = i;
                pattern1_found_ = true;
            }
            else if (compare_2_char(buff_check, pattern2) && !pattern2_found_ && pattern1_found_)
            {
                i_for_pattern_2_ = i;
                pattern2_found_ = true;
            }
            else
            {
                //std::cout<<buff_check<<std::endl;
            }
            check_index = 0;
        }
        else
        {
            check_index++;
        }

    }
    return ((i_for_pattern_2_ - i_for_pattern_1_)/4 - 1);
}


bool sha_ddf_sum (char data[], char pattern1[])
{
	// Mesin Mati FFFC
	// Mesin Hidup FFFD
	char buff_check[4];
    int check_index = 0;
    bool pattern_found_ = false;

    for(int i = 0; i < 4; i++)
    {
        buff_check[check_index] = data[i];
        if (check_index == 3)
        {
            if (compare_2_char(buff_check, pattern1))
            {
                pattern_found_ = true;
            }
            else
            {
            	pattern_found_ = false;
            }
            check_index = 0;
        }
        else
        {
            check_index++;
        }

    }
    return pattern_found_;
}


bool find_pattern (char data[], char pattern1[])
{
	// Mesin Mati FFFC
	// Mesin Hidup FFFD
	char buff_check[4];
    int check_index = 0;
    bool pattern_found_ = false;

    for(int i = 0; i < 4; i++)
    {
        buff_check[check_index] = data[i];
        if (check_index == 3)
        {
            if (compare_2_char(buff_check, pattern1))
            {
                pattern_found_ = true;
            }
            else
            {
            	pattern_found_ = false;
            }
            check_index = 0;
        }
        else
        {
            check_index++;
        }

    }
    return pattern_found_;
}
