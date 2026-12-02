// WC2 — ручная проверка каналов A и B с телефона.
// Прошей WeMos отдельно, отключи USB и собери стенд при снятом питании.
// Сеть Window-Test, пароль WindowTest26. Адрес http://192.168.4.1.

#include <Arduino.h>
#include <ESP8266WebServer.h>
#include <ESP8266WiFi.h>
#include <Ticker.h>

//==========================================================================================
// Настройки
//==========================================================================================

constexpr char WIFI_NAME[]     = "Window-Test";
constexpr char WIFI_PASSWORD[] = "WindowTest26";

constexpr uint32_t PULSE_MS    = 2000;
constexpr uint32_t RUN_MAX_MS  = 90000;
constexpr uint32_t LINK_MS     = 2000;
constexpr uint32_t PAUSE_MS    = 1000;

constexpr uint8_t A_PINS[] = {D5, D6};  // IN1, IN2 — JA
constexpr uint8_t B_PINS[] = {D7, D8};  // IN3, IN4 — JB1 / JB2

constexpr uint8_t HALL_PINS[]     = {D1, D2, D0};
constexpr uint16_t A0_ACTIVE_MAX  = 100;
constexpr uint16_t A0_FREE_MIN    = 170;
constexpr uint16_t A0_FREE_MAX    = 360;

//==========================================================================================
// Драйвер моторов
//==========================================================================================

enum Channel_t { CHANNEL_A, CHANNEL_B, CHANNEL_NONE };
enum Mode_t { STOPPED, PULSE, RUN, REVERSING };

struct Motor_t
{
    const uint8_t* pins;
    bool reverse;
};

static Motor_t motors[] = {{A_PINS, false}, {B_PINS, false}};
static Channel_t active = CHANNEL_NONE;
static Mode_t mode = STOPPED;
static uint32_t owner = 0;
static uint32_t started_at = 0;
static uint32_t last_contact = 0;
static uint32_t off_since = 0;
static Ticker motor_watchdog;

//——————————————————————————————————————————————————————————————————————————————————————————

/// Снимает сигнал с обоих входов канала.
static void MotorOff(Channel_t channel)
{
    digitalWrite(motors[channel].pins[0], LOW);
    digitalWrite(motors[channel].pins[1], LOW);
}

//——————————————————————————————————————————————————————————————————————————————————————————

/// Включает вход, соответствующий выбранному направлению.
static void MotorOn(Channel_t channel)
{
    MotorOff(channel);
    digitalWrite(motors[channel].pins[motors[channel].reverse], HIGH);
}

//——————————————————————————————————————————————————————————————————————————————————————————

/// Отключает активный канал и оставляет паузу до следующего пуска.
static void MotorStop(uint32_t now)
{
    if (mode == STOPPED)
        return;

    MotorOff(active);
    mode = STOPPED;
    active = CHANNEL_NONE;
    owner = 0;
    off_since = now;
}

//——————————————————————————————————————————————————————————————————————————————————————————

/// Останавливает мотор по таймеру или при потере связи с управляющей страницей.
static void MotorCheckTimeout()
{
    const uint32_t now = millis();

    if (mode == PULSE && now - started_at >= PULSE_MS)
        MotorStop(now);
    else if ((mode == RUN || mode == REVERSING) &&
             (now - started_at >= RUN_MAX_MS || now - last_contact >= LINK_MS))
        MotorStop(now);
}

//——————————————————————————————————————————————————————————————————————————————————————————

/// После паузы включает новое направление, если команда ещё действует.
static void MotorPoll()
{
    MotorCheckTimeout();

    if (mode == REVERSING && millis() - off_since >= PAUSE_MS)
    {
        MotorOn(active);
        mode = RUN;
    }
}

//——————————————————————————————————————————————————————————————————————————————————————————

/// Подготавливает выходы и запускает проверку таймеров отдельно от HTTP.
static void MotorInit()
{
    for (Channel_t channel : {CHANNEL_A, CHANNEL_B})
    {
        MotorOff(channel);

        for (unsigned i = 0; i < 2; ++i)
            pinMode(motors[channel].pins[i], OUTPUT);
    }

    off_since = millis() - PAUSE_MS;
    motor_watchdog.attach_ms(20, MotorCheckTimeout);
}

//==========================================================================================
// Страница управления
//==========================================================================================

static const char PAGE_HEAD[] PROGMEM = R"HTML(
<!doctype html>
<html lang="ru">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Проверка моторов WC2</title>
<style>
:root{font:16px system-ui,sans-serif;background:#eef3f1;color:#172c30}
body{max-width:760px;margin:auto;padding:16px}
h1{font-size:1.55rem;margin:4px 0 8px} h2{font-size:1.12rem;margin:0}
p{margin:8px 0}
#channels{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(270px,100%),1fr));gap:10px}
section,details{background:white;border-radius:12px;padding:14px}
details{margin-top:12px}
.row{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin:8px 0}
button{min-height:44px;border:1px solid #aebfba;border-radius:8px;background:white;color:inherit;font:inherit}
button[data-action="start"],button[aria-pressed="true"]{background:#086755;color:white;border-color:#086755}
button[data-action="stop"]{color:#8e291b;border-color:#bd6d61}
button:disabled{opacity:.55}
#message{min-height:1.4em}
</style>
</head>
<body>
<h1>Проверка моторов WC2</h1>
<p id="connection" role="status">Подключение к плате…</p>
<p id="timing"></p>
<main id="channels">
<section data-channel="A">
<h2>A · Створка · JA</h2>
</section>
<section data-channel="B">
<h2>B · Ручка · JB1 / JB2</h2>
</section>
</main>
<p id="message" role="status"></p>
<details>
<summary>Показания датчиков Холла</summary>
<p id="halls">Ожидаю данные…</p>
</details>
<template id="controls">
<p class="state"></p>
<div class="row">
<button type="button" data-action="direction" data-dir="+" disabled>Направление +</button>
<button type="button" data-action="direction" data-dir="-" disabled>Направление −</button>
</div>
<div class="row">
<button type="button" data-action="start" disabled>Пуск</button>
<button type="button" data-action="stop" disabled>Стоп</button>
</div>
<div class="row">
<button type="button" data-action="pulse" data-dir="+" disabled>Импульс +</button>
<button type="button" data-action="pulse" data-dir="-" disabled>Импульс −</button>
</div>
</template>
)HTML";

static const char PAGE_SCRIPT[] PROGMEM = R"HTML(
<script>
const cards = [...document.querySelectorAll('[data-channel]')];
const connection = document.querySelector('#connection');
const message = document.querySelector('#message');
const halls = document.querySelector('#halls');
const timing = document.querySelector('#timing');
const key = (crypto.getRandomValues(new Uint32Array(1))[0] || 1).toString(16);
let status = null;
let busy = false;
let polling = false;
let revision = 0;
let keepRun = false;

for (const card of cards)
    card.append(document.querySelector('#controls').content.cloneNode(true));

/** Показывает состояние каждого канала и доступные команды. */
function Render()
{
    connection.textContent = status ? 'Плата на связи' : 'Нет связи с платой';
    if (status)
        timing.textContent = 'Импульс — ' + status.pulseMs / 1000
            + ' с. Пуск — до ' + status.runMs / 1000 + ' с с открытой страницей.';
    for (const [index, card] of cards.entries())
    {
        const current = status && status.channel === card.dataset.channel;
        const mode = current ? status.mode : 0;
        const direction = status && status.directions[index];
        card.querySelector('.state').textContent = status
            ? ['Выключен', 'Импульс', 'Включён', 'Пауза перед реверсом'][mode]
            : 'Нет данных';

        for (const button of card.querySelectorAll('button'))
        {
            const action = button.dataset.action;
            if (action === 'direction')
                button.setAttribute('aria-pressed', String(button.dataset.dir === direction));

            if (action === 'stop')
                button.disabled = !status || !current;
            else if (action === 'direction')
                button.disabled = !status || busy || mode === 1;
            else
                button.disabled = !status || busy || status.mode !== 0 || !status.ready;
        }
    }

    const names = ['D1', 'D2', 'D0', 'A0'];
    halls.textContent = status
        ? names.map((name, i) => name + ' — ' +
            ['Свободен', 'Сработал', 'Проверь уровень'][status.halls[i]]).join(' · ')
            + ' · АЦП A0: ' + status.a0
        : 'Нет данных';
}

/** Получает состояния и продлевает работу только для видимой страницы. */
async function Poll()
{
    if (polling || busy)
        return;

    polling = true;
    const generation = revision;
    try
    {
        const response = await fetch('/status?key=' + (keepRun && !document.hidden ? key : ''),
            {cache: 'no-store', signal: AbortSignal.timeout(1400)});
        if (!response.ok)
            throw new Error();

        const sample = await response.json();
        if (generation === revision)
        {
            status = sample;
            if (sample.mode < 2)
                keepRun = false;
        }
    }
    catch
    {
        if (generation === revision)
        {
            status = null;
            keepRun = false;
        }
    }
    finally
    {
        polling = false;
        Render();
    }
}

/** Отправляет команду выбранного канала и отображает ответ платы. */
async function Command(channel, button)
{
    const action = button.dataset.action;
    if (button.disabled || (busy && action !== 'stop'))
        return;

    const generation = ++revision;
    busy = true;
    Render();
    try
    {
        const response = await fetch('/motor', {
            method: 'POST',
            headers: {'X-Window-Test': 'panel'},
            body: new URLSearchParams({channel, action, dir: button.dataset.dir || '', key}),
            signal: AbortSignal.timeout(1600)
        });
        const reply = await response.text();

        if (generation === revision)
        {
            message.textContent = channel + ' · ' + reply;
            if (action === 'start')
                keepRun = response.ok && !document.hidden;
        }
    }
    catch
    {
        if (generation === revision)
        {
            status = null;
            keepRun = false;
            message.textContent = 'Плата не подтвердила команду';
        }
    }
    finally
    {
        if (generation === revision)
        {
            busy = false;
            Poll();
        }
    }
}

for (const card of cards)
    card.addEventListener('click', event => {
        const button = event.target.closest('button');
        if (button)
            Command(card.dataset.channel, button);
    });

document.addEventListener('visibilitychange', () => {
    if (document.hidden)
        keepRun = false;
});

Poll();
setInterval(Poll, 350);
</script>
</body>
</html>
)HTML";

//==========================================================================================
// Wi-Fi и команды страницы
//==========================================================================================

static ESP8266WebServer server(80);
static bool wifi_ready = false;

//——————————————————————————————————————————————————————————————————————————————————————————

/// Разбирает идентификатор страницы, которая запустила непрерывный ход.
static uint32_t PageKey()
{
    const String key = server.arg("key");
    if (key.isEmpty() || key.length() > 8)
        return 0;

    uint32_t number = 0;
    for (char digit : key)
    {
        if (digit >= '0' && digit <= '9')
            number = number * 16 + (digit - '0');
        else if (digit >= 'a' && digit <= 'f')
            number = number * 16 + (digit - 'a' + 10);
        else
            return 0;
    }
    return number;
}

//——————————————————————————————————————————————————————————————————————————————————————————

/// Отправляет короткий ответ команды без кеширования.
static void Reply(int code, const char* text)
{
    server.sendHeader("Cache-Control", "no-store");
    server.send(code, "text/plain; charset=utf-8", text);
}

//——————————————————————————————————————————————————————————————————————————————————————————

/// Возвращает состояния моторов и датчиков, продлевает связь с текущей страницей.
static void SendStatus()
{
    const uint32_t key = PageKey();
    MotorCheckTimeout();
    if (key != 0 && key == owner)
        last_contact = millis();

    const unsigned raw = analogRead(A0);
    const int hall_a0 = raw <= A0_ACTIVE_MAX ? 1 :
                        (raw >= A0_FREE_MIN && raw <= A0_FREE_MAX ? 0 : 2);
    char json[192];

    snprintf(json, sizeof(json),
             "{\"channel\":\"%c\",\"mode\":%d,\"ready\":%s,\"directions\":[\"%c\",\"%c\"],"
             "\"halls\":[%d,%d,%d,%d],\"a0\":%u,\"pulseMs\":%u,\"runMs\":%u}",
             active == CHANNEL_NONE ? '-' : 'A' + active, mode,
             millis() - off_since >= PAUSE_MS ? "true" : "false",
             motors[CHANNEL_A].reverse ? '-' : '+', motors[CHANNEL_B].reverse ? '-' : '+',
             digitalRead(HALL_PINS[0]) == LOW, digitalRead(HALL_PINS[1]) == LOW,
             digitalRead(HALL_PINS[2]) == LOW, hall_a0, raw,
             static_cast<unsigned>(PULSE_MS), static_cast<unsigned>(RUN_MAX_MS));

    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", json);
}

//——————————————————————————————————————————————————————————————————————————————————————————

/// Разбирает явную команду и запускает, останавливает или меняет направление канала.
static void HandleMotor()
{
    if (server.header("X-Window-Test") != "panel")
        return Reply(403, "Открой панель проверки");

    const String name = server.arg("channel");
    const String action = server.arg("action");
    if (name != "A" && name != "B")
        return Reply(400, "Неизвестный канал");

    const Channel_t channel = name == "A" ? CHANNEL_A : CHANNEL_B;
    const uint32_t key = PageKey();
    const String direction = server.arg("dir");
    const bool reverse = direction == "-";
    MotorCheckTimeout();
    const uint32_t now = millis();

    if (action == "stop")
    {
        if (active == channel)
            MotorStop(now);
        return Reply(200, "Выключен");
    }

    if (key == 0)
        return Reply(400, "Обнови страницу");

    if ((action == "direction" || action == "pulse") && direction != "+" && direction != "-")
        return Reply(400, "Неизвестное направление");

    if (action == "direction")
    {
        if (active == channel)
        {
            if (mode == PULSE || key != owner)
                return Reply(409, "Сначала останови канал");

            if (motors[channel].reverse != reverse)
            {
                MotorOff(channel);
                off_since = now;
                mode = REVERSING;
            }
        }

        motors[channel].reverse = reverse;
        return Reply(200, reverse ? "Выбрано направление −" : "Выбрано направление +");
    }

    if (action != "start" && action != "pulse")
        return Reply(400, "Неизвестная команда");
    if (mode != STOPPED)
        return Reply(409, "Сначала останови работающий канал");
    if (now - off_since < PAUSE_MS)
        return Reply(409, "Подожди секунду после остановки");

    if (action == "pulse")
        motors[channel].reverse = reverse;

    active = channel;
    owner = action == "start" ? key : 0;
    started_at = last_contact = now;
    MotorOn(channel);
    mode = action == "start" ? RUN : PULSE;

    Reply(200, mode == RUN ? "Пуск" : "Импульс подан");
}

//——————————————————————————————————————————————————————————————————————————————————————————

/// Отдаёт обе части одной страницы прямо из флеш-памяти.
static void SendPage()
{
    server.sendHeader("Cache-Control", "no-store");
    server.setContentLength(sizeof(PAGE_HEAD) + sizeof(PAGE_SCRIPT) - 2);
    server.send_P(200, PSTR("text/html; charset=utf-8"), PAGE_HEAD);
    server.sendContent_P(PAGE_SCRIPT);
}

//——————————————————————————————————————————————————————————————————————————————————————————

/// Настраивает выходы, входы Холлов и локальную точку доступа.
void setup()
{
    MotorInit();
    for (uint8_t pin : HALL_PINS)
        pinMode(pin, INPUT);

    WiFi.persistent(false);
    WiFi.mode(WIFI_AP);
    wifi_ready = WiFi.softAP(WIFI_NAME, WIFI_PASSWORD);
    if (!wifi_ready)
        return;

    server.collectHeaders("X-Window-Test");
    server.on("/", HTTP_GET, SendPage);
    server.on("/status", HTTP_GET, SendStatus);
    server.on("/motor", HTTP_POST, HandleMotor);
    server.begin();
}

//——————————————————————————————————————————————————————————————————————————————————————————

/// Обрабатывает реверс и запросы страницы без ожидания конца импульса.
void loop()
{
    MotorPoll();
    if (wifi_ready)
        server.handleClient();
    delay(1);
}
