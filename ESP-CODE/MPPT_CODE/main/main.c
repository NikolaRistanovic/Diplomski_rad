#define MODE_SINGLE 1
#define MODE_CONT 2
#define ADC_MODE MODE_SINGLE
#define ONESHOT_FINE 1


#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "freertos/semphr.h"

#include "esp_timer.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "hal/gpio_ll.h"

#include "driver/mcpwm_prelude.h"

#if ADC_MODE == MODE_SINGLE
#include "esp_adc/adc_oneshot.h"
#include "hal/adc_oneshot_hal.h"
#include "hal/adc_hal_common.h"
#include "esp_private/adc_share_hw_ctrl.h"
#elif ADC_MODE == MODE_CONT
#include "esp_adc/adc_continuous.h"
#endif

#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

#include "led_strip.h"
//Inspiration code : https://github.com/espressif/esp-idf/blob/v6.1/examples/peripherals/adc/oneshot_read/main/oneshot_read_main.c
//Inspo 2 https://github.com/espressif/esp-idf/blob/v6.1/examples/peripherals/mcpwm/mcpwm_servo_control/main/mcpwm_servo_control_example_main.c

#define CONFIG_BLINK_LED_STRIP_BACKEND_SPI 1


const static char *TAG = "MPPT_SOFTWARE";


#define SW_RES          10000000  // 10MHz, 100ns per tick
#define SW_PER_IMP      100       // 100 ticks per cycle, 100kHz

#define F_SAMP SOC_ADC_SAMPLE_FREQ_THRES_HIGH

#define LED_PIN 21

#define GATE_PIN 1      //GPIO connected to MOSFET driver
#define VIN_PIN 2       //GPIO for ADC channel connected to Vin voltage divider
#define IIN_PIN 3       //GPIO for ADC channel connected to Iin current sensor
#define VOUT_PIN 10     //GPIO for ADC channel connected to Vout voltage divider
#define IOUT_PIN 9      //GPIO for ADC channel connected to Iout current sensor
#define ALARM_PIN 8     //GPIO connected to Alarm pin of overvoltage detector (Tripped -> Low)
#define RESET_PIN 7     //GPIO connected to Reset pin of overvoltage detector (Active LOW)


static led_strip_handle_t led_strip;

typedef struct {
    int vin;
    int iin;
    int vout;
    int iout;
} data;

typedef struct {
    float vin;
    float iin;
    float vout;
    float iout;
} dataA;

data ADCdata;
data Vdata;

//ADC Config
struct _CH_NO {
    adc_channel_t vin;
    adc_channel_t iin;
    adc_channel_t vout;
    adc_channel_t iout;
} ADC_CH;

uint8_t chNO[4];

typedef struct adc_oneshot_unit_ctx_t {
    adc_oneshot_hal_ctx_t hal;
    uint32_t unit_id;
    adc_ulp_mode_t ulp_mode;
} adc_oneshot_unit_ctx_t;

static adc_unit_t ADC_UNIT_NO = ADC_UNIT_1;

adc_cali_handle_t cali_handle;

adc_cali_curve_fitting_config_t cali_config = {
    .unit_id = ADC_UNIT_1,
    .atten = ADC_ATTEN_DB_12,
    .bitwidth = ADC_BITWIDTH_12
};

//Oneshot ADC
#if ADC_MODE == MODE_SINGLE
adc_oneshot_unit_handle_t adc1_handle;
adc_oneshot_unit_init_cfg_t init_config = {
    .unit_id = ADC_UNIT_1};

adc_oneshot_chan_cfg_t config = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12};
#endif

//Continuous ADC
#if ADC_MODE == MODE_CONT

adc_continuous_handle_t adc1_handle;

adc_continuous_handle_cfg_t init_config = {
    .max_store_buf_size = 8*SOC_ADC_DIGI_DATA_BYTES_PER_CONV,
    .conv_frame_size = 4*SOC_ADC_DIGI_DATA_BYTES_PER_CONV
};

adc_digi_pattern_config_t pattern[4];

adc_continuous_config_t config = {
    .sample_freq_hz = F_SAMP,
    .pattern_num = 4,
    .adc_pattern = pattern,
    .conv_mode = ADC_CONV_SINGLE_UNIT_1,
    .format = ADC_DIGI_OUTPUT_FORMAT_TYPE1
};


bool conv_done_callback(adc_continuous_handle_t handle, const adc_continuous_evt_data_t *edata, void *user_data);



adc_continuous_evt_cbs_t callbacks = {
    .on_conv_done = conv_done_callback
};
                


#endif

// adc_continuous_handle_cfg_t config_c;


//PWM config
//Timer Config
mcpwm_timer_handle_t timer = NULL;
mcpwm_timer_config_t timer_config = {
    .group_id = 0,
    .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
    .resolution_hz = SW_RES,
    .period_ticks = SW_PER_IMP,
    .count_mode = MCPWM_TIMER_COUNT_MODE_UP};

//Operator Config
mcpwm_oper_handle_t oper = NULL;
mcpwm_operator_config_t operator_config = {
    .group_id = 0}; // operator must be in the same group to the timer

//Comparator Config
mcpwm_cmpr_handle_t comparator = NULL;
mcpwm_comparator_config_t comparator_config = {
    .flags.update_cmp_on_tez = true};

//Generator Config
mcpwm_gen_handle_t generator = NULL;
mcpwm_generator_config_t generator_config = {
    .gen_gpio_num = GATE_PIN};


//---------------------------------------------//

void adc_init();
void pwm_init();
void set_led(uint8_t R, uint8_t G, uint8_t B);
void configure_led();
bool sample_ADC(data* out);
void setup_fine();
void raw_to_mV(data *raw, data *voltages);
void updateLed();

void updateState(TimerHandle_t xTimer);


volatile uint8_t kill_flag = 0;
volatile uint64_t start_time;
volatile uint64_t stop_time;

TimerHandle_t xMainTimer;
SemaphoreHandle_t xCaptureSemaphore;

static portMUX_TYPE my_spinlock = portMUX_INITIALIZER_UNLOCKED;


int16_t duty = 0;
const int16_t maxDuty = 70;
uint16_t iinoffset = 2538;
uint16_t ioutoffset = 2543;
int8_t kill = 0;
int8_t run = 0;
uint8_t show_samples = 0;
uint8_t show_power = 0;
uint8_t hClimb = 0;
uint8_t filter = 1;
int8_t climbStep = 5;

bool valid;

void app_main(void)
{

    // //-------------ADC1 Config---------------//
    ESP_LOGI(TAG,"FMAX : %d",SOC_ADC_SAMPLE_FREQ_THRES_HIGH);
    ESP_LOGI(TAG,"FMIN : %d",SOC_ADC_SAMPLE_FREQ_THRES_LOW);
    adc_init();

    ESP_LOGI(TAG, "calibration scheme version is %s", "Curve Fitting");
    ESP_ERROR_CHECK(adc_cali_create_scheme_curve_fitting(&cali_config, &cali_handle));


    //-------------MCPWM Config---------------//
    pwm_init();

    //-------------Config led-----------------//
    configure_led();
    set_led(255,0,0);

    //--------------GPIO init-----------------//
    gpio_set_level(RESET_PIN,1);
    gpio_set_direction(RESET_PIN,GPIO_MODE_OUTPUT);
    gpio_set_direction(ALARM_PIN,GPIO_MODE_INPUT);


    //----Set input stream to unbuffered------//
    setvbuf(stdin, NULL, _IONBF, 0);


    //RTOS shanenegans

    xCaptureSemaphore = xSemaphoreCreateBinary();
    if(xCaptureSemaphore == NULL){
        ESP_LOGI("RTOS","Failed to create semaphore");
    };
    
    
    //---Create and start RTOS timer----------//
    xMainTimer = xTimerCreate("Main Timer",pdMS_TO_TICKS(10),pdTRUE,NULL,updateState);
    if(xMainTimer == NULL){
        ESP_LOGI("RTOS","Failed to create timer");
    };

    ESP_LOGI(TAG,"Press 'r' to start/resume, press 's' to stop");
    
    while (1) {
        int c = getchar();

        if((char)c == 's'){xTimerStop(xMainTimer,0) ;run=0;ESP_LOGI(TAG,"STOPPED");};
        if((char)c == 'r'){xTimerStart(xMainTimer,0);run=1;ESP_LOGI(TAG,"RUNNING");};

        if(!kill || !hClimb){
            if((char)c == 'd' && duty > 0)  {duty -= 1;    ESP_LOGI(TAG,"Duty set to %d",duty);};
            if((char)c == 'D' && duty < maxDuty) {duty += 1;    ESP_LOGI(TAG,"Duty set to %d",duty);};
        }
        
        
        if((char)c == 'k'){duty=0;kill=1; ESP_LOGI(TAG,"Duty set to %d",duty);};

        
        if((char)c == 'f'){filter = 0;ESP_LOGI(TAG,"Filter is OFF");};
        if((char)c == 'F'){filter = 1;ESP_LOGI(TAG,"Filter is ON");};

        if((char)c == 'c'){hClimb = 0;ESP_LOGI(TAG,"Climber is OFF");};
        if((char)c == 'C'){hClimb = 1;ESP_LOGI(TAG,"Climber is ON");};

        if((char)c == 'v' && climbStep > 0) {climbStep--;ESP_LOGI(TAG,"Climb step set to %d",climbStep);};
        if((char)c == 'V' && climbStep < 10){climbStep++;ESP_LOGI(TAG,"Climb step set to %d",climbStep);};


        if((char)c == 't'){show_samples = !show_samples;};
        if((char)c == 'p'){show_power = !show_power;};

        updateLed();

        
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    #if ADC_MODE == MODE_SINGLE
    ESP_ERROR_CHECK(adc_oneshot_del_unit(adc1_handle));
    #elif ADC_MODE == MODE_CONT
    ESP_ERROR_CHECK(adc_continuous_deinit(adc1_handle));
    #endif
}

dataA avgmV;
data dataOut;
float k = 1;

uint32_t Pin;
uint32_t Pin_old;
uint32_t Pout;
int8_t climbDir = 1;

uint8_t counter = 0;

void updateState(TimerHandle_t xTimer){

    
    //Just in case Unit settings
    setup_fine();
    
    //Measuring sensors
    taskENTER_CRITICAL(&my_spinlock);

    mcpwm_generator_set_force_level(generator,0,true);
    valid = sample_ADC(&ADCdata);
    mcpwm_generator_set_force_level(generator,-1,true);

    taskEXIT_CRITICAL(&my_spinlock);
    //End measuring sensors


    //Signal conditioning
    raw_to_mV(&ADCdata, &Vdata);

    avgmV.vin   = (avgmV.vin  *(100-k)+(float)Vdata.vin  *k)/100;
    avgmV.iin   = (avgmV.iin  *(100-k)+(float)Vdata.iin  *k)/100;
    avgmV.vout  = (avgmV.vout *(100-k)+(float)Vdata.vout *k)/100;
    avgmV.iout  = (avgmV.iout *(100-k)+(float)Vdata.iout *k)/100;

    if(filter){
        dataOut.vin      = (int)avgmV.vin;
        dataOut.iin      = (int)avgmV.iin;
        dataOut.vout     = (int)avgmV.vout;
        dataOut.iout     = (int)avgmV.iout;
    }else{
        dataOut = Vdata;
    };
    //End signal conditioning

    counter++;
    if(counter < 100){return;};
    counter = 0;

    Pin = (uint32_t)(avgmV.vin*avgmV.iin);
    Pout = (uint32_t)(avgmV.vout*avgmV.iout);

    if(show_samples){
        ESP_LOGI(TAG,"timestamp");
        if(!show_power){
        printf("VI : %05d, II : %05d, VO : %05d, IO : %05d, D : %05d\n",dataOut.vin,dataOut.iin,dataOut.vout,dataOut.iout,duty);
        }else{
        printf("PI : %04d, PO : %04d, D : %03d\n",dataOut.vin*dataOut.iin/1000,dataOut.vout*dataOut.iout/1000,duty);
        }
    }


    if(hClimb){
        if(Pin <= Pin_old){climbDir = -climbDir;};
        duty = duty + climbDir*climbStep;
    }

    Pin_old = Pin;


    if(duty < 0){duty = 0;};
    if(duty > maxDuty){duty = maxDuty;};


    
    if(!kill){
        mcpwm_comparator_set_compare_value(comparator, SW_PER_IMP*duty/100);
    }else{
        mcpwm_comparator_set_compare_value(comparator, SW_PER_IMP*0/100);

    }
    

}

void updateLed(){
    uint16_t lstate=0;
    lstate |=  (run << 0);
    lstate |=  (hClimb << 1);

    switch(lstate & 0x03){
        case 0:
            set_led(0,0,50);
            break;
        case 1:
            set_led(0,50,0);
            break;
        case 2:
            set_led(50,0,50);
            break;
        case 3:
            set_led(50,50,0);
            break;

    }



}



#if ADC_MODE == MODE_SINGLE
void adc_init(){
    ESP_ERROR_CHECK(adc_oneshot_io_to_channel(VIN_PIN,  &ADC_UNIT_NO,&(ADC_CH.vin)));
    chNO[0] = ADC_CH.vin;
    ESP_ERROR_CHECK(adc_oneshot_io_to_channel(IIN_PIN,  &ADC_UNIT_NO,&(ADC_CH.iin)));
    chNO[1] = ADC_CH.iin;
    ESP_ERROR_CHECK(adc_oneshot_io_to_channel(VOUT_PIN, &ADC_UNIT_NO,&(ADC_CH.vout)));
    chNO[2] = ADC_CH.vout;
    ESP_ERROR_CHECK(adc_oneshot_io_to_channel(IOUT_PIN, &ADC_UNIT_NO,&(ADC_CH.iout)));
    chNO[3] = ADC_CH.iout;

    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc1_handle));

    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, ADC_CH.vin, &config));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, ADC_CH.iin, &config));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, ADC_CH.vout, &config));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, ADC_CH.iout, &config));
    ESP_LOGI(TAG, "Finished setting up ADC");
}

    #if ONESHOT_FINE == 0
        static portMUX_TYPE my_spinlock = portMUX_INITIALIZER_UNLOCKED;
        void sample_ADC(){
            taskENTER_CRITICAL(&my_spinlock);
            adc_oneshot_read(adc1_handle, ADC_CH.vin,   &data.vin);
            adc_oneshot_read(adc1_handle, ADC_CH.iin,   &data.iin);
            adc_oneshot_read(adc1_handle, ADC_CH.vout,  &data.vout);
            adc_oneshot_read(adc1_handle, ADC_CH.iout,  &data.iout);
            taskEXIT_CRITICAL(&my_spinlock);
        }
    #elif ONESHOT_FINE == 1
        void setup_fine(){
            adc_ll_set_sar_clk_div(ADC_UNIT_1, ADC_LL_SAR_CLK_DIV_DEFAULT(ADC_UNIT_1));
            adc_oneshot_ll_output_invert(ADC_UNIT_1, ADC_LL_DATA_INVERT_DEFAULT(ADC_UNIT_1));
            adc_hal_calibration_init(ADC_UNIT_1);
            adc_set_hw_calibration_code(ADC_UNIT_1, ADC_ATTEN_DB_12);
            adc_oneshot_ll_set_atten(ADC_UNIT_1, ADC_CH.vin, ADC_ATTEN_DB_12);
            adc_oneshot_ll_set_atten(ADC_UNIT_1, ADC_CH.iin, ADC_ATTEN_DB_12);
            adc_oneshot_ll_set_atten(ADC_UNIT_1, ADC_CH.vout, ADC_ATTEN_DB_12);
            adc_oneshot_ll_set_atten(ADC_UNIT_1, ADC_CH.iout, ADC_ATTEN_DB_12);
            adc_hal_set_controller(ADC_UNIT_1, (&(adc1_handle->hal))->work_mode);

        }

        bool sample_ADC(data* out){
            bool valid = true;

            adc_oneshot_ll_set_channel(ADC_UNIT_1, ADC_CH.vin);         //Upis u registar
            valid |= adc_oneshot_hal_convert(&(adc1_handle->hal), &(out->vin));

            adc_oneshot_ll_set_channel(ADC_UNIT_1, ADC_CH.iin);
            valid |= adc_oneshot_hal_convert(&(adc1_handle->hal), &(out->iin));

            adc_oneshot_ll_set_channel(ADC_UNIT_1, ADC_CH.vout);
            valid |= adc_oneshot_hal_convert(&(adc1_handle->hal), &(out->vout));

            adc_oneshot_ll_set_channel(ADC_UNIT_1, ADC_CH.iout);
            valid |= adc_oneshot_hal_convert(&(adc1_handle->hal), &(out->iout));
            return valid;
        }

        

        void raw_to_mV(data *raw, data *voltages){
            data temp;
            adc_cali_raw_to_voltage(cali_handle, raw->vin,    &(temp.vin)  );
            adc_cali_raw_to_voltage(cali_handle, raw->iin,    &(temp.iin)  );
            adc_cali_raw_to_voltage(cali_handle, raw->vout,   &(temp.vout) );
            adc_cali_raw_to_voltage(cali_handle, raw->iout,   &(temp.iout) );


            voltages->vin    =  (temp.vin * 10000)/882;
            
            
            voltages->iin    =  ((temp.iin-iinoffset)*52)/10;
            
            
            voltages->vout   =  (temp.vout * 10000)/882;
            
            
            voltages->iout   =  ((temp.iout-ioutoffset)*53)/10;
            
            
            
        }

    #endif

#elif ADC_MODE == MODE_CONT
void adc_init(){
    ESP_ERROR_CHECK(adc_continuous_io_to_channel(VIN_PIN,  &ADC_UNIT_NO,&(ADC_CH.vin)));
    ESP_ERROR_CHECK(adc_continuous_io_to_channel(IIN_PIN,  &ADC_UNIT_NO,&(ADC_CH.iin)));
    ESP_ERROR_CHECK(adc_continuous_io_to_channel(VOUT_PIN, &ADC_UNIT_NO,&(ADC_CH.vout)));
    ESP_ERROR_CHECK(adc_continuous_io_to_channel(IOUT_PIN, &ADC_UNIT_NO,&(ADC_CH.iout)));

    for(int i =0;i<4;i++){
        pattern[i].atten = ADC_ATTEN_DB_12;
        pattern[i].unit  = ADC_UNIT_1;
        pattern[i].bit_width = ADC_BITWIDTH_12;
        
    }

    pattern[0].channel=ADC_CH.vin;
    pattern[1].channel=ADC_CH.iin;
    pattern[2].channel=ADC_CH.vout;
    pattern[3].channel=ADC_CH.iout;

    config.adc_pattern = pattern;

    ESP_ERROR_CHECK(adc_continuous_new_handle(&init_config, &adc1_handle));
    ESP_ERROR_CHECK(adc_continuous_config(adc1_handle,&config));
    ESP_ERROR_CHECK(adc_continuous_register_event_callbacks(adc1_handle,&callbacks,NULL));
    // ESP_ERROR_CHECK(adc_continuous_stop(adc1_handle));
    ESP_LOGI(TAG,"Setup continuous ADC");

}

void sample_ADC(){

}
bool conv_done_callback(adc_continuous_handle_t handle, const adc_continuous_evt_data_t *edata, void *user_data){
    xSemaphoreGiveFromISR(xCaptureSemaphore,NULL);
    portYIELD_FROM_ISR(pdTRUE);
    return true;
}
#endif




void pwm_init(){
    //Create timer
    ESP_ERROR_CHECK(mcpwm_new_timer(&timer_config, &timer));

    //Create and connect operator
    ESP_ERROR_CHECK(mcpwm_new_operator(&operator_config, &oper));
    ESP_ERROR_CHECK(mcpwm_operator_connect_timer(oper, timer));

    //Create Comparator and generator
    ESP_ERROR_CHECK(mcpwm_new_comparator(oper, &comparator_config, &comparator));
    ESP_ERROR_CHECK(mcpwm_new_generator(oper, &generator_config, &generator));

    //Set the initial compare value
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(comparator, 0));
    //Go high on counter empty
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(
        generator,MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)));
    //Go low on compare threshold
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(
        generator,MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, comparator, MCPWM_GEN_ACTION_LOW)));

    ESP_LOGI(TAG, "Enable and start timer");
    ESP_ERROR_CHECK(mcpwm_timer_enable(timer));
    ESP_ERROR_CHECK(mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP));
    //Enable timer and start complete
}

void set_led(uint8_t R, uint8_t G, uint8_t B)
{
    /* Set the LED pixel using RGB from 0 (0%) to 255 (100%) for each color */
    led_strip_set_pixel(led_strip, 0, G, R, B);
    /* Refresh the strip to send data */
    led_strip_refresh(led_strip);
}

void configure_led()
{
    /* LED strip initialization with the GPIO and pixels number*/
    led_strip_config_t strip_config = {
        .strip_gpio_num = LED_PIN,
        .max_leds = 1, // at least one LED on board
    };
   
    led_strip_spi_config_t spi_config = {
        .spi_bus = SPI2_HOST,
        .flags.with_dma = true,
    };
    ESP_ERROR_CHECK(led_strip_new_spi_device(&strip_config, &spi_config, &led_strip));
    led_strip_clear(led_strip);
    ESP_LOGI(TAG,"Configured LED");

}

