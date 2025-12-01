

#include <zephyr/kernel.h>
#include <zephyr/device.h> //Va siempre
#include <zephyr/sys/printk.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/display.h>
#include <zephyr/display/mb_display.h> //Usar display
#include <math.h>
#include <zephyr/bluetooth/bluetooth.h> //Modulo BT
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h> //Interfaz con el hardware
#include <zephyr/logging/log.h>


LOG_MODULE_REGISTER(BLE, LOG_LEVEL_INF); // LOG_INF y LOG_ERR sustituyen a printk

char sonido[16];

//Declaro las imagenes
static const struct mb_image nombreMatriz[] = {
 				MB_IMAGE({0,0,0,0,0},
 					 {0,0,0,0,0},
 					 {0,0,0,0,0},
 					 {0,0,0,0,0},
 					 {1,1,1,1,1}),
 					 
 				MB_IMAGE({0,0,0,0,0},
 					 {0,0,0,0,0},
 					 {0,0,0,0,0},
 					 {1,1,1,1,1},
 					 {1,1,1,1,1}),
 				
 				MB_IMAGE({0,0,0,0,0},
 					 {0,0,0,0,0},
 					 {0,1,1,1,0},
 					 {1,1,1,1,1},
 					 {1,1,1,1,1}),
 					
 				MB_IMAGE({0,0,0,0,0},
 					 {0,1,1,1,0},
 					 {0,1,1,1,0},
 					 {1,1,1,1,1},
 					 {1,1,1,1,1}),
 					
 				MB_IMAGE({1,0,0,0,1},
 					 {0,1,0,1,0},
 					 {0,0,1,0,0},
 					 {0,1,0,1,1},
 					 {1,0,0,0,1})};




//PARA DAR DE ALTA LAS INTERRUPCIONES DE LOS BOTONES
// En esta seccion  generamos la interrupción para botón A (sw0)
#define BUTTON_A_NODE DT_ALIAS(sw0)
static const struct gpio_dt_spec bA= GPIO_DT_SPEC_GET(BUTTON_A_NODE, gpios);
static struct gpio_callback buttonA_cb;
//Funcion del callback 
static void buttonA_pressed(const struct device *dev, struct gpio_callback *cb,
                             uint32_t pins);

// En esta seccion  generamos la interrupción para botón B (sw0)
#define BUTTON_B_NODE DT_ALIAS(sw1)
static const struct gpio_dt_spec bB= GPIO_DT_SPEC_GET(BUTTON_B_NODE, gpios);
static struct gpio_callback buttonB_cb;
//Funcion del callback 
static void buttonB_pressed(const struct device *dev, struct gpio_callback *cb,
                             uint32_t pins);








//Encender el circuito del micrófono
static const struct gpio_dt_spec mic_power = 
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), mic_power_gpios);

//Especificar canal ADC para el microfono
static const struct adc_dt_spec adc_chan = 
	ADC_DT_SPEC_GET_BY_IDX(DT_PATH(zephyr_user), 0);

//Activa la matriz de leds ------------------------------------------------------******
static const struct device *display_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_display));


//Para establecer numero de muestras y ganancia
#define BUFFER_SIZE       512 //Tamaño del arreglo
#define NOISE_FLOOR       98  //Valor mínimo cuando hay silencio (90)
#define DIGITAL_GAIN      3   // Ganacia

//Define los valores de sonido que corresponden a cada nivel
#define LEVEL_1_THRESH    12  //Apenas si escucha algo
#define LEVEL_2_THRESH    24
#define LEVEL_3_THRESH    36
#define LEVEL_4_THRESH    48
#define LEVEL_5_THRESH    52 //Máximo ruido detectado

//BUffer donde el ADC escribe las muestras
static int16_t sample_buffer[BUFFER_SIZE];


//Calcula la amplitud del sonido
static int32_t calculate_amplitude(int16_t *buf, size_t len)
{
	int16_t min_val = 4095;
	int16_t max_val = 0;

	for (size_t i = 0; i < len; i++) {
		if (buf[i] < min_val) min_val = buf[i];
		if (buf[i] > max_val) max_val = buf[i];
	}
	return (int32_t)(max_val - min_val);
}








//CONFIGURACION DEL BLUE TOOTH /////////////////////////////////////////
// Importante, los UUID deben coincidir con los de la seccion GATT!!!!
static const struct bt_data ad[] = {
    // Zephyr soporta BLE pero no soporta BR/EDR
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    //BT Low Energy, NO listo para basic rate (conexion basica)
    
    // El UUID esta espejeado para la transmisión (los pares si se leen normal)
    BT_DATA_BYTES(BT_DATA_UUID128_ALL, 
        0xf0, 0xde, 0xbc, 0x9a, 0x78, 0x56, 0x34, 0x12, 
        0xf0, 0xde, 0xbc, 0x9a, 0x78, 0x56, 0x34, 0x12)
};

// Para que aparezca el nombre correcto cuando se haga el scanning
static const struct bt_data sd[] = {
    // El nombre esta definido en el prj.conf
    BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME, sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

static const struct bt_le_adv_param adv_params = {
    // Parametros de conexion, intervalos minimos y maximos.
    .options = BT_LE_ADV_OPT_CONN, //Te puedes conectar
    .interval_min = BT_GAP_ADV_FAST_INT_MIN_2, //Intervalos de tiempo para hacer la conexion
    .interval_max = BT_GAP_ADV_FAST_INT_MAX_2,
};


// BLE: caracteristica
static uint8_t value = 0; //Contador del boton A
static uint8_t valueB = 0; //Contador del boton B
static struct bt_conn *current_conn;


// Habiltación de la notificación
// Pregunta(me) que hace el '?' -> "if true ___, else ___"
static void button_ccc_cfg_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
    LOG_INF("Notificationes %s", value == BT_GATT_CCC_NOTIFY ? "habilitadas" : "deshabilitadas"); //En la terminal mostramos el mensaje
    
   
}


// Función que se ejecuta cuando se hace un "READ" del BT
static ssize_t read_level_value(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                void *buf, uint16_t len, uint16_t offset)
{
    const char *value = sonido;  

    return bt_gatt_attr_read(conn, attr, buf, len, offset, value, strlen(value));
}




// GATT 		//Nombre del servicio
BT_GATT_SERVICE_DEFINE(button_svc,
    // UUID es igual que en la definicion de UUIDs (tambien espejeado)
    BT_GATT_PRIMARY_SERVICE(BT_UUID_DECLARE_128(
        0xf0,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12, //  8 bytes inferiores
        0xf0,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12)), // 8 bytes superiores
    
    //Caracteristica para cuando use el boton A     
    BT_GATT_CHARACTERISTIC(BT_UUID_DECLARE_128(
        // Este UUID es ligeramente distinto, en lugar de f0 comienza con f1
        // Recuerda que esta espejeado, asi que en realidad termina con f1 
        0xf1,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12, 
        0xf0,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12),
        BT_GATT_CHRC_NOTIFY,
        BT_GATT_PERM_NONE,
        NULL, NULL, &value),
    BT_GATT_CCC(button_ccc_cfg_changed,
                BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),

     
    //Caracteristica del boton B   
    BT_GATT_CHARACTERISTIC(BT_UUID_DECLARE_128(
        // Este UUID es ligeramente distinto, en lugar de f0 comienza con f1
        // Recuerda que esta espejeado, asi que en realidad termina con f1 
        0xf2,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12, 
        0xf0,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12),
        BT_GATT_CHRC_NOTIFY,
        BT_GATT_PERM_NONE,
        NULL, NULL, &valueB),
        	   //Cuando cambia "valueB" manda notificacion
    BT_GATT_CCC(button_ccc_cfg_changed,
                BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
       
    
    //CARACTERISTICA DE LECTURA PARA EL SONIDO
    BT_GATT_CHARACTERISTIC(BT_UUID_DECLARE_128(
        // Este UUID es ligeramente distinto, en lugar de f0 comienza con f1
        // Recuerda que esta espejeado, asi que en realidad termina con f1 
        0xf3,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12, 
        0xf0,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12),
        BT_GATT_CHRC_READ,
        BT_GATT_PERM_READ,
        read_level_value, NULL, &sonido) //llamada al callback read_button_value
    
    //Aqui puedo agregar mas caracteristicas ------------------   
       
        
    
);

// Funciones (callbacks) de la conexion, ¿donde se estan llamando?
static void connected(struct bt_conn *conn, uint8_t err)
{
    //Todo lo que haga mal, lo clasifico en err
    if (err) {
        LOG_ERR("Hay un fallo en la conexion:( (err %u)", err);
    } else { //Todo lo que haga bien, lo muestro en conn
        current_conn = bt_conn_ref(conn);
        LOG_INF("Conectado :) ");
    }
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	
    LOG_INF("Se desconectó por... (razon # %u)", reason);
    if (current_conn) {
        bt_conn_unref(current_conn);
        current_conn = NULL;
    }
    // Reinicia el advertising (Anda de migajero el BLE -> Lo intenta otra vez)
    int ret = bt_le_adv_start(&adv_params, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
    if (ret) {
        LOG_ERR("No se puedo reiniciar el advertising (err %d)", ret);
    } else {
        LOG_INF("Se logra sin problema el advertising");
    }
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
    .connected = connected, //Si se conecta, llama a la funcion connected
    .disconnected = disconnected, //Si esta desconectado llama a la funcion disconnected
};







/////// configuracion de los botones
// ISR del buton A
static void buttonA_pressed(const struct device *dev, struct gpio_callback *cb,
                             uint32_t pins)
{
    value++;
    LOG_INF("Boton A presionado %d veces.", value);

    // Avisar al telefono que hubo un cambio
    if (current_conn) {
    //		Mando a llamar los ATRIBUTOS con &Servicio.attrs[#Atributo]
        bt_gatt_notify(current_conn, &button_svc.attrs[2], &value, sizeof(value));
    } else {
        LOG_INF("No hay cliente que reciba");
    }
}

// ISR del buton B
static void buttonB_pressed(const struct device *dev, struct gpio_callback *cb,
                             uint32_t pins)
{
    valueB++;
    LOG_INF("Boton B presionado %d veces.", valueB);

    // Avisar al telefono que hubo un cambio
    if (current_conn) {
    //		Mando a llamar los ATRIBUTOS con &Servicio.attrs[#Atributo]
    //Mandar desde esta ubicacion, este servicio 
        bt_gatt_notify(current_conn, &button_svc.attrs[4], &valueB, sizeof(valueB));
    } else {
        LOG_INF("No hay cliente que reciba");
    }
}





int main(void)
{
	printk("Micro:bit v2 Sound Meter Sample\n");
	
	struct mb_display *disp = mb_display_get(); //Apuntador del display en una estructura que se llama "disp"
 	
 	mb_display_get(); //Inicia el display
	
	//Verifica que los drivers del microfono estén listos
	if (!device_is_ready(mic_power.port) || 
	    !adc_is_ready_dt(&adc_chan) || 
	    !device_is_ready(display_dev)) {
		printk("Hardware initialization failed\n");
		return 0;
	}

	// Alimentar el circuito del micrófono
	gpio_pin_configure_dt(&mic_power, GPIO_OUTPUT_ACTIVE); //pin de alimentación como salida
	gpio_pin_set_dt(&mic_power, 1); 
	display_blanking_off(display_dev); //enciende el display!!!!!!!!!!!!!!!!!!!!!!!!!!!
	
	
	k_sleep(K_MSEC(100));

	//Configura canal ADC 
	adc_channel_setup_dt(&adc_chan);
	struct adc_sequence sequence = {
		.buffer = sample_buffer,
		.buffer_size = sizeof(sample_buffer),
	};
	adc_sequence_init_dt(&adc_chan, &sequence);
	
	
	//Variable que guarda el sonido registado en niveles preestablecidos
	int current_level = 0;

	
	
	
	
	//Iniciamos el BT
	int ret;

    	LOG_INF("...Inicializacion del BLE...");
    	
    	
    	
    	//Configucación de los botones:
    	
    	// Revision del GPIO (boton A)
    if (!device_is_ready(bA.port)) {
        LOG_ERR("El GPIO del boton A no inicio");
        return 0;
    }
    // Revision del GPIO (boton B)
    if (!device_is_ready(bB.port)) {
        LOG_ERR("El GPIO del boton B no inicio");
        return 0;
    }

    // Configuracion del boton A como entrada PULL UP 
    ret = gpio_pin_configure_dt(&bA, GPIO_INPUT | GPIO_PULL_UP);
    if (ret < 0) return 0;
    // Configuracion del boton B como entrada PULL UP 
    ret = gpio_pin_configure_dt(&bB, GPIO_INPUT | GPIO_PULL_UP);
    if (ret < 0) return 0;
	
    //Configuracion de la interrupcion del boton A
    gpio_init_callback(&buttonA_cb, buttonA_pressed, BIT(bA.pin));
    gpio_add_callback(bA.port, &buttonA_cb);
    gpio_pin_interrupt_configure_dt(&bA, GPIO_INT_EDGE_TO_ACTIVE);
    //Configuracion de la interrupcion del boton B
    gpio_init_callback(&buttonB_cb, buttonB_pressed, BIT(bB.pin));
    gpio_add_callback(bB.port, &buttonB_cb);
    gpio_pin_interrupt_configure_dt(&bB, GPIO_INT_EDGE_TO_ACTIVE);
    
    //////////////////////////////////////////////////////////////////////
    
    
    // Habilitar el BLE
    ret = bt_enable(NULL);
    if (ret) {
        LOG_ERR("No funciono el BLE :( (err %d)", ret);
        return 0;
    }
    LOG_INF("Bluetooth OK");
   

    // Permitir que el BLE sea visible
    ret = bt_le_adv_start(&adv_params, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
    if (ret) {
        LOG_ERR("El Advertising no fue posible :( (err %d)", ret);
        return 0;
    }
    LOG_INF("El Advertising funciona, busca a: %s", CONFIG_BT_DEVICE_NAME);
    
    

	while (1) {
		int ret = adc_read_dt(&adc_chan, &sequence); //BLoquea y llena el sample buffer
		if (ret == 0) {
			// Mandamos valores a la función "calculate_amplitude" para calcular la amplitud
			int32_t raw_amp = calculate_amplitude(sample_buffer, BUFFER_SIZE);
			
			
			//Evita saturar el micrófono con el ruido de fondo
			int32_t signal = raw_amp - NOISE_FLOOR;
			if (signal < 0) signal = 0;

			//Aplica una ganancia para apreciar mejor la voz
			int32_t boosted = signal * DIGITAL_GAIN;
			
			//Muestro mis lecturas en el minicom.
//AQUI VER VALORES			//printk("raw_amp = %d, signal = %d, boosted = %d, nivel = %d\n",
       			//(int)raw_amp, (int)signal, (int)boosted, current_level);

			//compara la lectura con los niveles de sonido establecidos
			//Guarda el nivel en la variable "target_level"
			int target_level = 0;
			if (boosted > LEVEL_5_THRESH) target_level = 5;
			else if (boosted > LEVEL_4_THRESH) target_level = 4;
			else if (boosted > LEVEL_3_THRESH) target_level = 3;
			else if (boosted > LEVEL_2_THRESH) target_level = 2;
			else if (boosted > LEVEL_1_THRESH) target_level = 1;

			
			
			//Para que suva y baje "suavemente" de nivel, lo hacemos nivel por nivel
			if (target_level > current_level) { //EN caso de más ruido
				current_level = target_level;
			} else if (target_level < current_level) { //EN caso de menos ruido
				if (current_level > 0) current_level--; 
			}


			//Agregamos las condicionales para mostrar la imagen según el nivel.
			if (current_level == 1){
				mb_display_image(disp,MB_DISPLAY_MODE_SINGLE,3*MSEC_PER_SEC,&nombreMatriz[0],1);
				
			}
			if (current_level == 2){
				mb_display_image(disp,MB_DISPLAY_MODE_SINGLE,3*MSEC_PER_SEC,&nombreMatriz[1],1);
				
			}
			if (current_level == 3){
				mb_display_image(disp,MB_DISPLAY_MODE_SINGLE,3*MSEC_PER_SEC,&nombreMatriz[2],1);
				
			}
			if (current_level == 4){
				mb_display_image(disp,MB_DISPLAY_MODE_SINGLE,3*MSEC_PER_SEC,&nombreMatriz[3],1);
				
			}
			if (current_level == 5){
				mb_display_image(disp,MB_DISPLAY_MODE_SINGLE,3*MSEC_PER_SEC,&nombreMatriz[4],1);
				
			}
	
 		
	    // guardar en sonido el valor de current level
	    
	    snprintf(sonido, sizeof(sonido), "%d", current_level);

 		
		}
		k_sleep(K_MSEC(50));
	}
	return 0;
}
