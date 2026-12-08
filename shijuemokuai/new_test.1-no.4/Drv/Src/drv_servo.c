#include "drv_servo.h"
#include "usart.h"

static char buf[128];
static uint16_t len;

static void put_str(const char *s)
{
   uint16_t k;
   for (k=0; s[k] != '\0'; k++)
   {
      buf[len] = s[k];
      len++;

   }

}
static void put_uint4(uint16_t v) //p或者t
{
   buf[len] = '0' + (v / 1000) % 10;
   len++;

   buf[len] = '0' + (v / 100) % 10;
   len++;

   buf[len] = '0' + (v / 10) % 10;
   len++;

   buf[len] = '0' + v % 10;
   len++;
}
static void put_uint3(uint16_t v) //id
{
   buf[len] = '0' + (v / 100) % 10;
   len++;
   buf[len] = '0' + (v / 10) % 10;
   len++;
   buf[len] = '0' + v % 10;
   len++;
}
void drv_servo_send_one(uint8_t id, uint16_t p, uint16_t t_ms)//调试用
{
   len = 0;

   buf[len] = '#';   len++;
   put_uint3(id);
   buf[len] = 'P';   len++;
   put_uint4(p);
   buf[len] = 'T';   len++;
   put_uint4(t_ms);
   buf[len] = '!';   len++;

   HAL_UART_Transmit(&huart3, (uint8_t *)buf, len, 10);
}
void drv_servo_send_sync(const uint16_t p[4], uint16_t t_ms)//四个舵机一起动
{
   uint16_t k;

   len = 0;

   put_str("{G0000");

   for (k = 0; k < 4; k++)
   {
      buf[len] = '#';   len++;
      put_uint3(k + 1);
      buf[len] = 'P';   len++;
      put_uint4(p[k]);
      buf[len] = 'T';   len++;
      put_uint4(t_ms);
      buf[len] = '!';   len++;
   }

   buf[len] = '}';  len++;

   HAL_UART_Transmit(&huart3, (uint8_t *)buf, len, 10);
}
//换算,将角度换算成p
uint16_t drv_servo_angle_to_p(uint16_t angle_deg)
{
   return (uint16_t)(500 + angle_deg * 2000 / 270);
}