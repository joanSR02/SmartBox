#include "esp_system.h"

#include "esp_camera.h"
#include "esp_vfs_fat.h"
#include "driver/spi_common.h"
#include "driver/spi_master.h"
#include "sdmmc_cmd.h"

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_spp_api.h"
#include "esp_err.h"
#include "sdkconfig.h"
#include "driver/gpio.h"

#include "nvs_flash.h"

#include "protocolo.h"
#include "dirent.h"
#include "ff.h"   // Importante para f_mkdir()

// ================= PIN MAP AiThinker =================
#define CAM_PIN_PWDN 32
#define CAM_PIN_RESET -1
#define CAM_PIN_XCLK 0
#define CAM_PIN_SIOD 26
#define CAM_PIN_SIOC 27

#define CAM_PIN_D7 35
#define CAM_PIN_D6 34
#define CAM_PIN_D5 39
#define CAM_PIN_D4 36
#define CAM_PIN_D3 21
#define CAM_PIN_D2 19
#define CAM_PIN_D1 18
#define CAM_PIN_D0 5
#define CAM_PIN_VSYNC 25
#define CAM_PIN_HREF 23
#define CAM_PIN_PCLK 22

// SD SPI pins
#define PIN_NUM_MISO 2
#define PIN_NUM_MOSI 15
#define PIN_NUM_CLK  14
#define PIN_NUM_CS   13

#define BUTTON_GPIO 12  // Pin del botón

static const char *TAG = "CAM_SD_EXAMPLE";
//#define BOARD_ESP32CAM_AITHINKER 1

// ================= VARIABLES GLOBALES PROTOCOLO DL/T 645-1997 =================
bool result_frame_ant_exists  = false;
dlt645_frame_t result_frame_ant = {0};

// ================= TRAMA DE DESBLOQUEO =================
uint8_t trama_data_unlock[] = {
    0x35, 0xCC, 0xBB, 0xAA, 0x38, 0x33, 0x33, 0x33, 0x4D, 0x34, 0x33, 0x33, 0x33, 0x34, 0x34, 0xCC
};
uint8_t num_serie[] = {
    0x96, 0x19, 0x00, 0x00, 0x20, 0x10
};

// ================= DEFINICIONES ESP32 BLUETOOTH CLASIC =================
#define TAG "BT_SPP"
#define DEVICE_NAME     "SMARTBOX_102000001996"
#define SPP_SERVER_NAME "ESP32_SPP_SERVER"
// ================= CAMERA CONFIG =================
static camera_config_t camera_config = {
    .pin_pwdn = CAM_PIN_PWDN,
    .pin_reset = CAM_PIN_RESET,
    .pin_xclk = CAM_PIN_XCLK,
    .pin_sccb_sda = CAM_PIN_SIOD,
    .pin_sccb_scl = CAM_PIN_SIOC,
    .pin_d7 = CAM_PIN_D7,
    .pin_d6 = CAM_PIN_D6,
    .pin_d5 = CAM_PIN_D5,
    .pin_d4 = CAM_PIN_D4,
    .pin_d3 = CAM_PIN_D3,
    .pin_d2 = CAM_PIN_D2,
    .pin_d1 = CAM_PIN_D1,
    .pin_d0 = CAM_PIN_D0,
    .pin_vsync = CAM_PIN_VSYNC,
    .pin_href = CAM_PIN_HREF,
    .pin_pclk = CAM_PIN_PCLK,
    .xclk_freq_hz = 10000000,
    .ledc_timer = LEDC_TIMER_0,
    .ledc_channel = LEDC_CHANNEL_0,
    .pixel_format = PIXFORMAT_JPEG,
    .frame_size = FRAMESIZE_QVGA,
    .jpeg_quality = 30,
    .fb_count = 1,
    .fb_location = CAMERA_FB_IN_DRAM,
    .grab_mode = CAMERA_GRAB_WHEN_EMPTY,
};
TaskHandle_t tareaFotoHandle = NULL;
// ================= INIT CAMERA =================
static esp_err_t init_camera() {
    esp_err_t err = esp_camera_init(&camera_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Camera Init Failed");
        return err;
    }
    return ESP_OK;
}

// ================= INIT SD =================
static esp_err_t init_sd() {
    esp_err_t ret;

    // Configura el host SPI
    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    
    // Configura los pines SPI
    spi_bus_config_t bus_cfg = {
        .mosi_io_num = PIN_NUM_MOSI,
        .miso_io_num = PIN_NUM_MISO,
        .sclk_io_num = PIN_NUM_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4000,
    };

    ret = spi_bus_initialize(host.slot, &bus_cfg, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize SPI bus: %s", esp_err_to_name(ret));
        return ret;
    }

    // Configura dispositivo SPI para la SD
    sdspi_device_config_t dev_config = SDSPI_DEVICE_CONFIG_DEFAULT();
    dev_config.gpio_cs = PIN_NUM_CS;
    dev_config.host_id = host.slot;

    // Configura montaje
    esp_vfs_fat_mount_config_t mount_config = {
        .format_if_mount_failed = false,
        .max_files = 5
    };

    sdmmc_card_t* card;
    ret = esp_vfs_fat_sdspi_mount("/sdcard", &host, &dev_config, &mount_config, &card);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to mount SD card: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "SD card mounted successfully!");
    return ESP_OK;
}

static uint32_t spp_handle = 0;
int get_next_event_number(void)
{
    DIR *dir = opendir("/sdcard");
    if (!dir) {
        ESP_LOGE("SD", "No se pudo abrir /sdcard");
        return -1;
    }

    struct dirent *entry;
    int max_event = 0;

    while ((entry = readdir(dir)) != NULL) {

        // Solo carpetas
        if (entry->d_type != DT_DIR)
            continue;

        int num;
        // Detecta nombres tipo "event_5"
        if (sscanf(entry->d_name, "EVENT_%d", &num) == 1) {
            if (num > max_event)
                max_event = num;
        }
    }

    closedir(dir);

    return max_event + 1;  // La siguiente carpeta disponible
}
int crear_carpeta_evento(void)
{
    int next = get_next_event_number();
    if (next < 1) return -1;
    ESP_LOGI("SD", "Creando carpeta para evento: event_%d", next);
    char folder_path[64];
    snprintf(folder_path, sizeof(folder_path), "/event_%d", next);

    FRESULT res = f_mkdir(folder_path);
    if (res == FR_OK) {
        ESP_LOGI("SD", "Carpeta creada: %s", folder_path);
    } else if (res == FR_EXIST) {
        ESP_LOGW("SD", "La carpeta ya existe: %s", folder_path);
    } else {
        ESP_LOGE("SD", "Error creando carpeta (%d): %s", res, folder_path);
    }
    return next;
}


void tareaTomarFotos(void *pvParameters) {

    int created_event = crear_carpeta_evento();
    if (created_event < 1) {
        ESP_LOGE(TAG, "No se pudo crear carpeta de evento");
        return;
    }

    char folder_path[64];
    snprintf(folder_path, sizeof(folder_path),
             "/sdcard/event_%d", created_event);

    const int interval_ms = 30000;  // 30 segundos
    const int total_minutos = 5;
    const int repeticiones = (total_minutos * 60) / 30;  // 10 repeticiones

    int pic_num = 0;

    for (int i = 0; i < repeticiones; i++) {

        ESP_LOGI(TAG, "Taking picture...");

        camera_fb_t *pic = esp_camera_fb_get();
        if (!pic) {
            ESP_LOGE(TAG, "Failed to get frame buffer");
            vTaskDelay(5000 / portTICK_PERIOD_MS);
            continue;
        }

        // Generar nombre de archivo
        char path[128];
        snprintf(path, sizeof(path),
                 "%s/%03d.jpg", folder_path, pic_num++);

        FILE *f = fopen(path, "wb");
        if (!f) {
            ESP_LOGE(TAG, "Failed to open file for writing: %s", path);
        } else {
            fwrite(pic->buf, 1, pic->len, f);
            fclose(f);
            ESP_LOGI(TAG, "Saved file to %s", path);
        }

        esp_camera_fb_return(pic);

        vTaskDelay(interval_ms / portTICK_PERIOD_MS);
    }
    ESP_LOGI(TAG, "Tarea de fotos completada.");
    vTaskDelete(NULL);
    tareaFotoHandle = NULL;
}

void abrirSmartbox() {
    gpio_set_level(GPIO_NUM_16, 1);
    vTaskDelay(250 / portTICK_PERIOD_MS);
    gpio_set_level(GPIO_NUM_16, 0);
    if (tareaFotoHandle == NULL) {  // evitar crearla doble
        ESP_LOGI("ABRIR", "Trama unlock recibida. Iniciando tarea de fotos...");

        xTaskCreate(
            tareaTomarFotos,        // función
            "tarea_fotos",          // nombre
            1024,                   // stack
            NULL,                   // parámetros
            5,                      // prioridad
            &tareaFotoHandle        // handle
        );
    }
}
static void procesamiento_trama(dlt645_frame_t *frame)
{
    ESP_LOGI("PROTOCOLO", "Procesando trama DL/T 645-1997...");
    switch (frame ->control_code)
    {
    case (0x1c):// Desbloqueo
        ESP_LOGI("PROTOCOLO", "Trama de desbloqueo recibida");
        if (sizeof(trama_data_unlock) != frame->len_data) {
            ESP_LOGE("PROTOCOLO", "Longitud de datos inválida para trama de desbloqueo");
            return;
        }
        if (memcmp(frame->data, trama_data_unlock, sizeof(trama_data_unlock)) == 0){//0 si son iguales // =!0 si son diferentes
            ESP_LOGI("PROTOCOLO", "Trama de desbloqueo válida recibida");
            abrirSmartbox();
        } else {
            ESP_LOGE("PROTOCOLO", "Trama de desbloqueo inválida");
        }

        break;
    case (0x11):// Lectura de datos
        /* code */
        break;
    default:
        break;
    }
    // Aquí puedes agregar el procesamiento específico de la trama recibida
    // Por ejemplo, extraer datos, responder, etc.
}
bool static validar_numSerie(dlt645_frame_t *frame)
{
    return (memcmp(frame->address, num_serie, 6) == 0);
}
static void esp_spp_cb(esp_spp_cb_event_t event, esp_spp_cb_param_t *param)
{
    switch (event) {
        case ESP_SPP_INIT_EVT:
            ESP_LOGI(TAG, "SPP iniciado OK");
            esp_bt_gap_set_device_name(DEVICE_NAME);
            esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
            esp_spp_start_srv(ESP_SPP_SEC_NONE, ESP_SPP_ROLE_SLAVE, 0, SPP_SERVER_NAME);
            break;

        case ESP_SPP_SRV_OPEN_EVT:
            spp_handle = param->srv_open.handle;
            ESP_LOGI(TAG, "Cliente conectado! Handle: %lu", spp_handle);
            esp_spp_write(spp_handle, 20, (uint8_t*)"Hola desde ESP32!\r\n");
            break;

        case ESP_SPP_CLOSE_EVT:
            ESP_LOGI(TAG, "Cliente desconectado");
            spp_handle = 0;
            break;

        case ESP_SPP_DATA_IND_EVT: {
            uint8_t buf[256] = {0};
            int len = param->data_ind.len < sizeof(buf)-1 ? param->data_ind.len : sizeof(buf)-1;
            memcpy(buf, param->data_ind.data, len);
            //ESP_LOGI(TAG, "Recibido: %s", buf);
            parseState_t rpta = protocolo_dlt645((uint8_t *)buf, len);
            if (rpta == dataComplete) {
                print_frame(&frame_ant);
                if(!validar_numSerie(&frame_ant)){
                    ESP_LOGI("PROTOCOLO", "Número de serie inválido");
                }
                procesamiento_trama(&frame_ant);
            } else if (rpta == waittingData) {
                ESP_LOGI("PROTOCOLO", "Trama DL/T 645-1997 incompleta, esperando más datos");
            } else if (rpta == dataError) {
                ESP_LOGE("PROTOCOLO", "Error al procesar la trama DL/T 645-1997");
            }
            break;
        }
        default:
            break;
    }
}

void bluetooth_init(void)
{
    esp_err_t ret;

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();//configuración por defecto
    ret = esp_bt_controller_init(&bt_cfg);
    if (ret) { ESP_LOGE(TAG, "Fallo init controlador BT: %s (0x%x)", esp_err_to_name(ret), ret); return; }

    /* Seleccionar modo del controlador según si BLE está habilitado en sdkconfig
       Si BLE y Classic están activos, usar BTDM (Dual Mode). */
#if CONFIG_BT_BLE_ENABLED
    ESP_LOGI(TAG, "Habilitando controlador en modo BTDM (Classic + BLE)");
    ret = esp_bt_controller_enable(ESP_BT_MODE_BTDM);
#else
    ESP_LOGI(TAG, "Habilitando controlador en modo Classic BT");
    ret = esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT);
#endif
    if (ret) { ESP_LOGE(TAG, "Fallo enable Classic BT: %s (0x%x)", esp_err_to_name(ret), ret); return; }

    ret = esp_bluedroid_init();
    if (ret) { ESP_LOGE(TAG, "Fallo init Bluedroid: %s (0x%x)", esp_err_to_name(ret), ret); return; }

    ret = esp_bluedroid_enable();
    if (ret) { ESP_LOGE(TAG, "Fallo enable Bluedroid: %s (0x%x)", esp_err_to_name(ret), ret); return; }

    esp_spp_register_callback(esp_spp_cb);
    esp_spp_init(ESP_SPP_MODE_CB);
}

void app_main(void)
{
    // Inicializar NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    gpio_reset_pin(GPIO_NUM_4);
    gpio_set_direction(GPIO_NUM_4, GPIO_MODE_OUTPUT);
    gpio_set_level(GPIO_NUM_4, 0);

    gpio_reset_pin(GPIO_NUM_16);
    gpio_set_direction(GPIO_NUM_16, GPIO_MODE_OUTPUT);
    gpio_set_level(GPIO_NUM_16, 0);

    ESP_LOGI(TAG, "Iniciando Bluetooth Classic SPP...");
    bluetooth_init();

    ESP_LOGI(TAG, "Listo! Busca \"%s\" en tu móvil y conéctate", DEVICE_NAME);




    if (init_sd() != ESP_OK) {
        ESP_LOGE(TAG, "SD init failed!");
        return;
    }


    if (init_camera() != ESP_OK) {
        ESP_LOGE(TAG, "Camera init failed!");
        return;
    }
}