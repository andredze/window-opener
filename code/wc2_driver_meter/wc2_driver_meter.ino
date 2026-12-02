// WC2 — замер выходов драйвера мультиметром.
//
// Первый запуск: прошей WeMos отдельно от макетки и отключи USB.
// Отключи моторы от JA, JB1 и JB2 и верни WeMos на обесточенную макетку.
// Подай питание и подключись с телефона к Window-Test (пароль WindowTest26).
// Открой http://192.168.4.1.
//
// Используй этот скетч со снятыми моторами. Стендовый импульс длится 2 секунды.

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>

//==========================================================================================
// Настройки
//==========================================================================================

/// Открывает кнопки для замера напряжения на выходах драйвера.
constexpr bool ENABLE_MOTOR_TEST = true;

constexpr char WIFI_NAME[]     = "Window-Test";
constexpr char WIFI_PASSWORD[] = "WindowTest26";

constexpr uint8_t WINDOW_OPEN_PIN   = D1;  // H1.3
constexpr uint8_t WINDOW_CLOSED_PIN = D2;  // H1.4
constexpr uint8_t HANDLE_FREE_PIN   = D0;  // H2.3
constexpr uint8_t HANDLE_LOCKED_PIN = A0;  // H2.4, делитель R4/R5

constexpr uint8_t WINDOW_IN1_PIN = D5;  // IN1, мотор JA
constexpr uint8_t WINDOW_IN2_PIN = D6;  // IN2
constexpr uint8_t HANDLE_IN1_PIN = D7;  // IN3, общий канал JB1/JB2
constexpr uint8_t HANDLE_IN2_PIN = D8;  // IN4

constexpr uint16_t A0_ACTIVE_MAX = 100;
constexpr uint16_t A0_FREE_MIN   = 170;
constexpr uint16_t A0_FREE_MAX   = 360;

constexpr uint32_t MOTOR_PULSE_MS = 2000;
constexpr uint32_t MOTOR_PAUSE_MS = 1000;
constexpr uint32_t MOTOR_ARM_MS   = 8000;

//==========================================================================================
// Типы и объявления функций
//==========================================================================================

enum Channel_t{ CHANNEL_WINDOW, CHANNEL_HANDLE };
enum HallState_t { HALL_FREE, HALL_ACTIVE, HALL_UNCERTAIN };
enum HallIndex_t { HALL_OPEN, HALL_CLOSED, HALL_UNLOCKED, HALL_LOCKED, HALL_COUNT };

struct HallSnapshot_t
{
    HallState_t states[HALL_COUNT];
    uint16_t    a0_raw;
};

enum MotorResult_t{
    MOTOR_READY,
    MOTOR_DONE,
    MOTOR_DISABLED,
    MOTOR_COOLDOWN
};

//——————————————————————————————————————————————————————————————————————————————————————————

void HallInit();
HallSnapshot_t HallRead();
bool HallWasChecked(Channel_t channel);
void MotorInit();
MotorResult_t MotorCanPulse();
MotorResult_t MotorPulse(Channel_t channel, bool reverse);
void WebPanelInit();
void WebPanelPoll();
static unsigned FirstHallIndex(Channel_t channel);
static HallState_t ReadDigitalHall(uint8_t pin);
static HallState_t ReadAnalogHall(uint16_t raw);
static void SendMotorResult(MotorResult_t result);

//==========================================================================================
// Датчики Холла
//==========================================================================================

static uint8_t seen_active = 0;
static uint8_t seen_free   = 0;

//==========================================================================================

/// Возвращает индекс первого датчика из пары выбранного канала.
static unsigned FirstHallIndex(Channel_t channel)
{
    return channel == CHANNEL_WINDOW ? HALL_OPEN : HALL_UNLOCKED;
}

//==========================================================================================

/// Преобразует уровень цифрового входа A3144 в состояние датчика.
static HallState_t ReadDigitalHall(uint8_t pin)
{
    return digitalRead(pin) == LOW ? HALL_ACTIVE : HALL_FREE;
}

//==========================================================================================

/// Различает два ожидаемых диапазона делителя и сомнительные значения.
static HallState_t ReadAnalogHall(uint16_t raw)
{
    if (raw <= A0_ACTIVE_MAX)
        return HALL_ACTIVE;

    if (raw >= A0_FREE_MIN && raw <= A0_FREE_MAX)
        return HALL_FREE;

    return HALL_UNCERTAIN;
}

//==========================================================================================

/// Настраивает входы. Подтяжки и делитель находятся на макетке.
void HallInit()
{
    pinMode(WINDOW_OPEN_PIN,   INPUT);
    pinMode(WINDOW_CLOSED_PIN, INPUT);
    pinMode(HANDLE_FREE_PIN,   INPUT);
}

//==========================================================================================

/// Считывает четыре входа и запоминает замеченные после старта состояния.
HallSnapshot_t HallRead()
{
    const uint16_t raw = analogRead(HANDLE_LOCKED_PIN);
    HallSnapshot_t sample =
    {
        { ReadDigitalHall(WINDOW_OPEN_PIN),
          ReadDigitalHall(WINDOW_CLOSED_PIN),
          ReadDigitalHall(HANDLE_FREE_PIN),
          ReadAnalogHall(raw) },
        raw
    };

    for (unsigned i = 0; i < HALL_COUNT; i++)
    {
        const uint8_t bit = 1u << i;

        if (sample.states[i] == HALL_ACTIVE)
            seen_active |= bit;
        if (sample.states[i] == HALL_FREE)
            seen_free |= bit;
    }

    return sample;
}

//==========================================================================================

/// Проверяет, наблюдались ли у каждого датчика канала оба состояния.
bool HallWasChecked(Channel_t channel)
{
    const uint8_t mask = 3u << FirstHallIndex(channel);
    return (seen_active & seen_free & mask) == mask;
}

//==========================================================================================

// Драйвер моторов
//==========================================================================================

static const uint8_t DRIVE_PINS[][2] =
{
    { WINDOW_IN1_PIN, WINDOW_IN2_PIN },
    { HANDLE_IN1_PIN, HANDLE_IN2_PIN }
};

static uint32_t last_pulse_end = 0;

//==========================================================================================

/// Снимает управляющий сигнал со всех четырёх входов драйвера.
static void StopMotors()
{
    for (const auto& pair : DRIVE_PINS)
    {
        digitalWrite(pair[0], LOW);
        digitalWrite(pair[1], LOW);
    }
}

//==========================================================================================

/// Устанавливает LOW на всех входах драйвера перед запуском сети.
void MotorInit()
{
    StopMotors();

    for (const auto& pair : DRIVE_PINS)
    {
        pinMode(pair[0], OUTPUT);
        pinMode(pair[1], OUTPUT);
    }

    last_pulse_end = millis() - MOTOR_PAUSE_MS;
}

//==========================================================================================

/// Проверяет режим прошивки и паузу после импульса.
MotorResult_t MotorCanPulse()
{
    if (!ENABLE_MOTOR_TEST)
        return MOTOR_DISABLED;
    if (millis() - last_pulse_end < MOTOR_PAUSE_MS)
        return MOTOR_COOLDOWN;

    return MOTOR_READY;
}

//==========================================================================================

/// Повторно проверяет условия, даёт один импульс и сбрасывает выходы в LOW.
MotorResult_t MotorPulse(Channel_t channel, bool reverse)
{
    const MotorResult_t check = MotorCanPulse();

    if (check != MOTOR_READY)
        return check;

    StopMotors();

    digitalWrite(DRIVE_PINS[channel][reverse], HIGH);
    delay(MOTOR_PULSE_MS);

    StopMotors();
    last_pulse_end = millis();
    return MOTOR_DONE;
}

//==========================================================================================
// Страница проверки
//==========================================================================================

static const char WEB_PAGE[] PROGMEM = R"HTML(
<!doctype html>
<html lang="ru">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Проверка драйвера мультиметром</title>
<style>
:root { font-family: system-ui, sans-serif; color: #1b2e33; background: #edf2ef; }
body { margin: 0 auto; max-width: 620px; padding: 18px; }
h1 { margin: 6px 0 16px; font-size: 1.65rem; }
h2 { margin: 0 0 10px; font-size: 1.15rem; }
section { padding: 16px; background: white; border-radius: 12px; margin-bottom: 12px; }
p { margin: 8px 0; }
dl { margin: 0; }
dl div { display: flex; justify-content: space-between; gap: 8px; padding: 9px 0; border-top: 1px solid #e4e9e7; }
dd { margin: 0; text-align: right; color: #40545a; }
dd.active { color: #00684f; font-weight: 700; }
dd.uncertain { color: #9c450c; }
.buttons { display: grid; grid-template-columns: repeat(2, 1fr); gap: 8px; margin-top: 10px; }
button, select { min-height: 44px; padding: 8px; border-radius: 7px; font: inherit; }
button { border: 0; background: #006850; color: white; }
button:disabled { background: #e2e8e5; color: #4a5759; }
select { width: 100%; background: white; border: 1px solid #879a9d; margin: 6px 0; }
</style>
</head>
<body>
<h1>Проверка драйвера мультиметром</h1>
<section>
<h2>Датчики Холла</h2>
<p id="connection" role="status">Подключение к плате…</p>
<dl>
<div><dt>Створка открыта · D1</dt><dd id="d1">—</dd></div>
<div><dt>Створка закрыта · D2</dt><dd id="d2">—</dd></div>
<div><dt>Ручка отперта · D0</dt><dd id="d0">—</dd></div>
<div><dt>Ручка заперта · A0</dt><dd id="a0">—</dd></div>
</dl>
<p id="adc">A0 — ожидаю показания.</p>
<p id="checked">Проверка датчиков — ожидаю данные.</p>
</section>
<section>
<h2>Драйвер моторов</h2>
<p id="mode" role="status">Ожидаю данные о режиме прошивки.</p>
<div id="motor-controls" hidden>
<p><strong>Отключи моторы от JA, JB1 и JB2.</strong> Показания Холлов выводятся для справки.</p>
<label for="channel">Канал драйвера</label>
<select id="channel">
<option value="window">A · JA (створка)</option>
<option value="handle">B · JB1 / JB2 (ручка)</option>
</select>
<button id="arm" disabled>Разрешить один импульс</button>
<div class="buttons">
<button id="forward" disabled>Импульс +</button>
<button id="reverse" disabled>Импульс −</button>
</div>
<p id="result" role="status"></p>
</div>
</section>
<script>
const hallFields = ['d1', 'd2', 'd0', 'a0'].map(id => document.getElementById(id));
const controls   = document.getElementById('motor-controls');
const connection = document.getElementById('connection');
const adc        = document.getElementById('adc');
const checked    = document.getElementById('checked');
const mode       = document.getElementById('mode');
const channel    = document.getElementById('channel');
const arm        = document.getElementById('arm');
const forward    = document.getElementById('forward');
const reverse    = document.getElementById('reverse');
const result     = document.getElementById('result');
let online       = false;
let busy         = false;
let polling      = false;
let motorEnabled = false;
let token        = '';
let tokenUntil   = 0;
let armDuration  = 0;

//==========================================================================================

/** Переключает кнопки по состоянию соединения и сроку разрешения. */
function UpdateButtons()
{
    const canControl = motorEnabled && online && !busy;
    const permitted = token !== '' && performance.now() < tokenUntil;
    arm.disabled = !canControl;
    channel.disabled = busy;
    forward.disabled = reverse.disabled = !canControl || !permitted;
}

//==========================================================================================

/** Обновляет показания и сбрасывает разрешение при потере связи. */
async function RefreshStatus()
{
    UpdateButtons();

    if (polling || busy)
        return;

    polling = true;
    try
    {
        const response = await fetch('/status', {cache: 'no-store', signal: AbortSignal.timeout(5000)});
        if (!response.ok)
            throw new Error();

        const status = await response.json();
        online = true;
        motorEnabled = status.motorEnabled;
        armDuration = status.armMs;
        connection.textContent = 'Плата на связи';
        controls.hidden = !motorEnabled;
        mode.textContent = motorEnabled
            ? 'Кнопки + и − задают полярность. Один импульс длится около ' + status.pulseMs + ' мс.'
            : 'Режим датчиков. Моторный тест отключён в настройках скетча.';

        for (let i = 0; i < hallFields.length; i++)
        {
            const state = status.halls[i];
            hallFields[i].textContent = ['Свободен', 'Сработал', 'Проверь уровень'][state];
            hallFields[i].classList.toggle('active', state === 1);
            hallFields[i].classList.toggle('uncertain', state === 2);
        }

        adc.textContent = 'A0 — ' + status.a0 + ' из 1023';
        checked.textContent = 'Датчики проверены\u2009— створка: ' + (status.windowChecked ? 'да' : 'нет')
            + ', ручка: ' + (status.handleChecked ? 'да' : 'нет');
    }
    catch
    {
        online = false;
        token = '';
        connection.textContent = 'Связь с платой потеряна';
        adc.textContent = 'A0 — нет данных';
        checked.textContent = 'Проверка датчиков — нет данных';

        for (const field of hallFields)
        {
            field.textContent = '—';
            field.classList.remove('active', 'uncertain');
        }
    }
    finally
    {
        polling = false;
        UpdateButtons();
    }
}

//==========================================================================================

/** Отправляет явную команду и удерживает кнопки заблокированными до ответа. */
async function SendCommand(path, fields)
{
    busy = true;
    UpdateButtons();
    try
    {
        const response = await fetch(path, {
            method: 'POST',
            headers: {'X-Window-Test': 'panel'},
            body: new URLSearchParams(fields),
            signal: AbortSignal.timeout(5000)
        });
        return {ok: response.ok, text: await response.text()};
    }
    catch
    {
        online = false;
        token = '';
        return {ok: false, text: 'Ответ не получен. Проверь связь с платой.'};
    }
    finally
    {
        busy = false;
        UpdateButtons();
    }
}

//==========================================================================================

/** Запрашивает краткое разрешение для выбранного канала. */
async function ArmMotor()
{
    if (arm.disabled)
        return;

    token = '';
    tokenUntil = performance.now() + armDuration;
    const reply = await SendCommand('/arm', {channel: channel.value});
    token = reply.ok ? reply.text : '';
    result.textContent = reply.ok ? 'Выбери + или − в течение ' + armDuration / 1000 + ' с' : reply.text;
    UpdateButtons();
}

//==========================================================================================

/** Расходует локальное разрешение перед отправкой одного импульса. */
async function RunMotor(direction)
{
    if (forward.disabled)
        return;

    const currentToken = token;
    token = '';
    const reply = await SendCommand('/pulse', {token: currentToken, direction});
    result.textContent = reply.text;
    RefreshStatus();
}

//==========================================================================================

/** Требует нового разрешения после выбора другого канала. */
function ChangeChannel()
{
    token = '';
    result.textContent = '';
    UpdateButtons();
}

arm.addEventListener('click', ArmMotor);
forward.addEventListener('click', () => RunMotor('forward'));
reverse.addEventListener('click', () => RunMotor('reverse'));
channel.addEventListener('change', ChangeChannel);
RefreshStatus();
setInterval(RefreshStatus, 400);
</script>
</body>
</html>
)HTML";

//==========================================================================================
// Wi-Fi и обработка команд
//==========================================================================================

static ESP8266WebServer server(80);
static bool wifi_ready = false;

static struct
{
    Channel_t channel;
    uint32_t  token;
    uint32_t  started_at;
} permit = {};

//==========================================================================================

/// Готовит ответ без кеширования, чтобы панель показывала текущие данные.
static void SendText(int code, const char* text)
{
    server.sendHeader("Cache-Control", "no-store");
    server.send(code, "text/plain; charset=utf-8", text);
}

//==========================================================================================

/// Проверяет заголовок, который панель добавляет к управляющим POST-запросам.
static bool IsPanelRequest()
{
    if (server.header("X-Window-Test") == "panel")
        return true;

    SendText(403, "Открой панель проверки");
    return false;
}

//==========================================================================================

/// Передаёт состояния и отметки проверки датчиков для обоих каналов.
static void SendStatus()
{
    const HallSnapshot_t sample = HallRead();
    char json[192];

    snprintf(json, sizeof(json),
             "{\"halls\":[%d,%d,%d,%d],\"a0\":%u,"
             "\"windowChecked\":%s,\"handleChecked\":%s,\"motorEnabled\":%s,"
             "\"pulseMs\":%u,\"armMs\":%u}",
             sample.states[HALL_OPEN], sample.states[HALL_CLOSED],
             sample.states[HALL_UNLOCKED], sample.states[HALL_LOCKED],
             static_cast<unsigned>(sample.a0_raw),
             HallWasChecked(CHANNEL_WINDOW) ? "true" : "false",
             HallWasChecked(CHANNEL_HANDLE) ? "true" : "false",
             ENABLE_MOTOR_TEST ? "true" : "false",
             static_cast<unsigned>(MOTOR_PULSE_MS), static_cast<unsigned>(MOTOR_ARM_MS));

    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", json);
}

//==========================================================================================

/// Возвращает результат команды и пояснение для пользователя.
static void SendMotorResult(MotorResult_t result)
{
    switch (result)
    {
        case MOTOR_DONE:
            SendText(200, "Импульс подан. Выходы отключены");
            break;
        case MOTOR_DISABLED:
            SendText(403, "Моторный тест отключён в настройках скетча");
            break;
        case MOTOR_COOLDOWN:
            SendText(429, "Подожди секунду после предыдущего импульса");
            break;
        default:
            SendText(500, "Ошибка команды");
            break;
    }
}

//==========================================================================================

/// Выдаёт разрешение на один импульс для выбранного канала на восемь секунд.
static void ArmMotor()
{
    if (!IsPanelRequest())
        return;

    permit.token = 0;
    const String name = server.arg("channel");

    if (name != "window" && name != "handle")
    {
        SendText(400, "Неизвестный канал");
        return;
    }

    const Channel_t channel = name == "window" ? CHANNEL_WINDOW : CHANNEL_HANDLE;
    const MotorResult_t check = MotorCanPulse();

    if (check != MOTOR_READY)
    {
        SendMotorResult(check);
        return;
    }

    permit.channel    = channel;
    permit.started_at = millis();
    permit.token      = ESP.random() | 1u;
    SendText(200, String(permit.token).c_str());
}

//==========================================================================================

/// Проверяет разрешение и расходует его перед попыткой дать импульс.
static void RunMotor()
{
    if (!IsPanelRequest())
        return;

    if (permit.token == 0 || millis() - permit.started_at >= MOTOR_ARM_MS ||
        server.arg("token") != String(permit.token))
    {
        SendText(409, "Нажми «Разрешить один импульс»");
        return;
    }

    permit.token = 0;
    const String direction = server.arg("direction");

    if (direction != "forward" && direction != "reverse")
    {
        SendText(400, "Неизвестное направление");
        return;
    }

    SendMotorResult(MotorPulse(permit.channel, direction == "reverse"));
}

//==========================================================================================

/// Отдаёт страницу целиком из флеш-памяти ESP8266.
static void SendPage()
{
    server.sendHeader("Cache-Control", "no-store");
    server.send_P(200, PSTR("text/html; charset=utf-8"), WEB_PAGE);
}

//==========================================================================================

/// Запускает локальную точку доступа и HTTP-панель при успешном старте Wi-Fi.
void WebPanelInit()
{
    WiFi.persistent(false);
    WiFi.mode(WIFI_AP);
    wifi_ready = WiFi.softAP(WIFI_NAME, WIFI_PASSWORD);

    if (!wifi_ready)
        return;

    server.collectHeaders("X-Window-Test");
    server.on("/",       HTTP_GET,  SendPage);
    server.on("/status", HTTP_GET,  SendStatus);
    server.on("/arm",    HTTP_POST, ArmMotor);
    server.on("/pulse",  HTTP_POST, RunMotor);
    server.begin();
}

//==========================================================================================

/// Обрабатывает запросы панели при работающей точке доступа.
void WebPanelPoll()
{
    if (wifi_ready)
        server.handleClient();
}

//==========================================================================================
// Точка входа Arduino
//==========================================================================================

/// Сначала выставляет безопасные уровни драйвера, затем запускает датчики и Wi-Fi.
void setup()
{
    MotorInit();
    HallInit();
    WebPanelInit();
}

//==========================================================================================

/// Обрабатывает запросы панели и оставляет процессор сетевому стеку между запросами.
void loop()
{
    WebPanelPoll();
    delay(1);
}
