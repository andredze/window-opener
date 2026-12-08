// WC2 · WeMos D1 mini / ESP8266 · веб-пульт открывателя.
// Прошей WeMos отдельно от макетки. После прошивки отключи USB.
// Подключись к Wi-Fi WC2-Window и открой http://192.168.4.1.
#include <Arduino.h>
#include <EEPROM.h>
#include <ESP8266WebServer.h>
#include <ESP8266WiFi.h>
#include <Ticker.h>

//==========================================================================================
// Настройки
//——————————————————————————————————————————————————————————————————————————————————————————

constexpr char WIFI_NAME[] = "WC2-Window";
constexpr char WIFI_PASSWORD[] = "WindowWC2-26";

constexpr uint32_t JOG_MS = 160;
constexpr uint32_t MOTOR_PAUSE_MS = 350;
constexpr uint32_t LINK_TIMEOUT_MS = 2200;
constexpr uint32_t LOOP_TIMEOUT_MS = 180;
constexpr uint32_t HALL_SETTLE_MS = 24;
constexpr uint32_t HALL_SAMPLE_MS = 8;
constexpr int A0_ACTIVE_MAX = 100;
constexpr int A0_FREE_MIN = 170;
constexpr int A0_FREE_MAX = 360;
constexpr int A0_MIN_GAP = 35;
constexpr uint32_t CALIBRATION_MAGIC = 0x57433231;
constexpr uint32_t SASH_MAGIC = 0x57433253;

enum End_t : uint8_t { SASH_OPEN, SASH_CLOSED, HANDLE_UNLOCKED, HANDLE_LOCKED, NO_END };
enum Hall_t : uint8_t { FREE, ACTIVE, UNCERTAIN };
enum Goal_t : uint8_t { NO_GOAL, AUTO_SASH, JOG, MANUAL_RUN };
enum Message_t : uint8_t
{
    READY, OPERATING, DONE, STOPPED, SENSOR_ERROR, LINK_LOST, LOOP_STALLED, JOG_DONE
};

struct HallInput_t
{
    Hall_t raw = UNCERTAIN;
    Hall_t stable = UNCERTAIN;
    uint32_t changed = 0;
};

// Порядок физических входов: два Холла створки, два Холла ручки.
enum Input_t : uint8_t { HALL_D1, HALL_D2, HALL_D0, HALL_A0 };
enum CalibrationFlag_t : uint8_t
{
    SWAP_SASH_HALLS = 1, SWAP_HANDLE_HALLS = 2, REVERSE_SASH_MOTOR = 4
};

struct Calibration_t
{
    uint32_t magic;
    uint16_t a0_active;
    uint16_t a0_free;
    uint8_t flags;
};

struct SashSetup
{
    uint32_t magic;
    uint8_t open_hall;   // 0 = D1, 1 = D2. Второй вход отмечает закрытие.
    uint8_t open_motor;  // 0 = D5, 1 = D6.
};

static const uint8_t MOTOR_OUTPUT[] = {D5, D6, D7, D8};
static Calibration_t calibration = {};
static SashSetup sash_setup = {};

static ESP8266WebServer server(80);
static Ticker guard;
static HallInput_t halls[4];
static uint16_t a0 = 0;
static uint32_t sampled_at = 0;
static uint32_t last_off = 0;
static Goal_t goal = NO_GOAL;
static End_t target = NO_END;
static Message_t message = READY;
static uint32_t owner = 0;
static bool bracelet_enabled = false;
static bool bracelet_motion = false;
static volatile uint32_t started_at = 0;
static volatile uint32_t last_contact = 0;
static volatile uint32_t last_loop = 0;
static volatile bool pulsing = false;
static volatile bool driving = false;
static volatile Message_t guard_stop = READY;

//==========================================================================================
// Датчики и привод
//——————————————————————————————————————————————————————————————————————————————————————————

// Проверяет запись калибровки, прочитанную из flash или только что измеренную.
static bool ValidCalibration(const Calibration_t& value)
{
    return value.magic == CALIBRATION_MAGIC && !(value.flags & 0xF0) &&
           value.a0_free <= 1023 && int(value.a0_free) - int(value.a0_active) >= A0_MIN_GAP;
}

// Возвращает состояние A0 по двум измеренным уровням с зазором между ними.
static Hall_t AnalogState(int sample)
{
    if (!ValidCalibration(calibration))
    {
        if (sample <= A0_ACTIVE_MAX)
            return ACTIVE;
        return sample >= A0_FREE_MIN && sample <= A0_FREE_MAX ? FREE : UNCERTAIN;
    }

    const int gap = calibration.a0_free - calibration.a0_active;
    const int middle = calibration.a0_active + gap / 2;
    const int band = gap / 8;
    const int max_free = calibration.a0_free + max(45, gap / 2);
    if (sample <= middle - band)
        return ACTIVE;
    return sample >= middle + band && sample <= max_free ? FREE : UNCERTAIN;
}

static bool SashConfigured()
{
    return sash_setup.magic == SASH_MAGIC && sash_setup.open_hall < 2 && sash_setup.open_motor < 2;
}

static Hall_t EndState(End_t end)
{
    if (end < HANDLE_UNLOCKED)
        return SashConfigured() ? halls[uint8_t(end) ^ sash_setup.open_hall].stable : UNCERTAIN;
    return halls[uint8_t(end) ^ bool(calibration.flags & SWAP_HANDLE_HALLS)].stable;
}

// Читает три цифровых Холла и A0. Принимает состояние после короткого фильтра дребезга.
static void SampleHalls(uint32_t now)
{
    if (now - sampled_at < HALL_SAMPLE_MS)
        return;

    sampled_at = now;
    a0 = analogRead(A0);
    const Hall_t sample[] = {
        digitalRead(D1) == LOW ? ACTIVE : FREE,
        digitalRead(D2) == LOW ? ACTIVE : FREE,
        digitalRead(D0) == LOW ? ACTIVE : FREE,
        AnalogState(a0)
    };

    for (unsigned i = 0; i < 4; ++i)
    {
        if (sample[i] != halls[i].raw)
        {
            halls[i].raw = sample[i];
            halls[i].changed = now;
        }
        else if (now - halls[i].changed >= HALL_SETTLE_MS)
            halls[i].stable = sample[i];
    }
}

static bool SashHallsHealthy()
{
    const Hall_t first = halls[HALL_D1].stable;
    const Hall_t second = halls[HALL_D2].stable;
    return first != UNCERTAIN && second != UNCERTAIN &&
           !(first == ACTIVE && second == ACTIVE);
}

// Снимает питание со всех направлений драйвера.
static void OutputsOff()
{
    for (uint8_t pin : MOTOR_OUTPUT)
        digitalWrite(pin, LOW);
    driving = false;
}

// Останавливает операцию и запоминает причину для веб-пульта.
static void StopMotion(Message_t reason, uint32_t now)
{
    if (goal != NO_GOAL || driving)
        last_off = now;
    OutputsOff();
    goal = NO_GOAL;
    target = NO_END;
    pulsing = false;
    owner = 0;
    bracelet_motion = false;
    message = reason;
    guard_stop = READY;
}

// Отключает мотор, если сетевой обработчик задержал основной цикл.
static void GuardTick()
{
    if (!driving)
        return;
    const uint32_t now = millis();
    if (now - last_contact >= LINK_TIMEOUT_MS)
        guard_stop = LINK_LOST;
    else if (pulsing && now - started_at >= JOG_MS)
        guard_stop = JOG_DONE;
    else if (now - last_loop >= LOOP_TIMEOUT_MS)
        guard_stop = LOOP_STALLED;
    else
        return;
    OutputsOff();
}

// Автоход управляет только створкой. Ручной пуск ждёт «Стоп», импульс сам завершается.
static void MotionPoll(uint32_t now)
{
    last_loop = now;
    if (goal == NO_GOAL)
        return;

    if (guard_stop != READY || now - last_contact >= LINK_TIMEOUT_MS)
    {
        StopMotion(guard_stop != READY ? guard_stop : LINK_LOST, now);
        return;
    }

    if (goal == AUTO_SASH)
    {
        if (!SashHallsHealthy())
        {
            StopMotion(SENSOR_ERROR, now);
            return;
        }
        if (EndState(target) == ACTIVE)
        {
            StopMotion(DONE, now);
            return;
        }
    }

    if (driving || now - last_off < MOTOR_PAUSE_MS)
        return;

    const uint8_t output = goal == AUTO_SASH
        ? uint8_t(target) ^ sash_setup.open_motor
        : uint8_t(target);
    pulsing = goal == JOG;
    started_at = now;
    digitalWrite(MOTOR_OUTPUT[output], HIGH);
    driving = true;
}

//==========================================================================================
// HTTP
//——————————————————————————————————————————————————————————————————————————————————————————

// Отличает запросы локальной страницы от обычных запросов сторонних сайтов.
static bool IsPanelRequest()
{
    if (server.header("X-WC2") == "panel")
        return true;
    server.send(403, "text/plain", "Forbidden");
    return false;
}

// Читает ключ вкладки, которая запустила движение.
static uint32_t ClientKey()
{
    const String value = server.arg("key");
    if (value.isEmpty() || value.length() > 8)
        return 0;
    char* end = nullptr;
    const unsigned long key = strtoul(value.c_str(), &end, 16);
    return end && *end == '\0' ? key : 0;
}

// Возвращает состояния и продлевает работу только для вкладки, запустившей движение.
static void SendStatus()
{
    if (!IsPanelRequest())
        return;

    const uint32_t now = millis();
    SampleHalls(now);
    MotionPoll(now);
    if (owner && ClientKey() == owner)
        last_contact = now;

    char status[400];
    snprintf(status, sizeof(status),
             "{\"hall\":[%u,%u,%u,%u],\"raw\":[%u,%u,%u,%u],\"a0\":%u,"
             "\"moving\":%u,\"manual\":%u,\"target\":%u,\"message\":%u,"
             "\"configured\":%u,\"openHall\":%u,\"openMotor\":%u,\"handleCalibrated\":%u,\"handleSwap\":%u,"
             "\"armed\":%u,\"healthy\":%u,\"calibrated\":%u,\"calibrating\":0}",
             unsigned(EndState(SASH_OPEN)), unsigned(EndState(SASH_CLOSED)),
             unsigned(EndState(HANDLE_UNLOCKED)), unsigned(EndState(HANDLE_LOCKED)),
             unsigned(halls[HALL_D1].stable), unsigned(halls[HALL_D2].stable),
             unsigned(halls[HALL_D0].stable), unsigned(halls[HALL_A0].stable),
             unsigned(a0), unsigned(goal != NO_GOAL),
             goal == JOG ? 1U : goal == MANUAL_RUN ? 2U : 0U,
             unsigned(target), unsigned(message), unsigned(SashConfigured()),
             unsigned(sash_setup.open_hall), unsigned(sash_setup.open_motor),
             unsigned(ValidCalibration(calibration)), unsigned(bool(calibration.flags & SWAP_HANDLE_HALLS)),
             unsigned(bracelet_enabled), unsigned(SashHallsHealthy()), unsigned(SashConfigured()));
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", status);
}

// Принимает команды пульта. Остановка доступна даже при ошибке датчиков.
static void ReceiveCommand()
{
    if (!IsPanelRequest())
        return;

    const String command = server.arg("do");
    const uint32_t now = millis();
    if (command == "stop" || command == "leave")
    {
        if (command == "stop" || (owner && owner == ClientKey()))
            StopMotion(STOPPED, now);
        server.send(204, "text/plain", "");
        return;
    }

    if (command == "bracelet-on" || command == "bracelet-off")
    {
        bracelet_enabled = command == "bracelet-on";
        if (!bracelet_enabled && bracelet_motion)
            StopMotion(STOPPED, now);
        server.send(204, "text/plain", "");
        return;
    }
    // «open» и «close» — команды уже прошитого браслета. Пульт использует sash-*.
    const bool remote = command == "open" || command == "close";
    if (remote && !bracelet_enabled)
    {
        server.send(403, "text/plain; charset=utf-8", "Команды браслета выключены.");
        return;
    }

    SampleHalls(now);
    MotionPoll(now);
    if (goal != NO_GOAL)
    {
        server.send(409, "text/plain; charset=utf-8", "Сначала останови текущее движение.");
        return;
    }
    if (command == "sash-setup")
    {
        const String hall = server.arg("hall");
        const String motor = server.arg("motor");
        if ((hall != "0" && hall != "1") || (motor != "0" && motor != "1"))
        {
            server.send(400, "text/plain; charset=utf-8", "Выбери датчик и направление открытия.");
            return;
        }
        const SashSetup value{SASH_MAGIC, uint8_t(hall[0] - '0'), uint8_t(motor[0] - '0')};
        EEPROM.put(sizeof(Calibration_t), value);
        if (!EEPROM.commit())
        {
            EEPROM.put(sizeof(Calibration_t), sash_setup);
            server.send(500, "text/plain; charset=utf-8", "Не удалось сохранить настройки.");
            return;
        }
        sash_setup = value;
        message = READY;
        server.send(204, "text/plain", "");
        return;
    }

    const uint32_t key = ClientKey();
    if (!key)
    {
        server.send(400, "text/plain; charset=utf-8", "Обнови страницу.");
        return;
    }

    if (remote || command == "sash-open" || command == "sash-close")
    {
        if (!SashConfigured() || !SashHallsHealthy())
        {
            server.send(409, "text/plain; charset=utf-8", "Выбери концевики створки и проверь D1 и D2.");
            return;
        }
        goal = AUTO_SASH;
        target = (command == "sash-open" || command == "open") ? SASH_OPEN : SASH_CLOSED;
        bracelet_motion = remote;
    }
    else if (command.length() == 4 && (command.startsWith("jog") || command.startsWith("run")) &&
             command[3] >= '0' && command[3] <= '3')
    {
        goal = command[0] == 'j' ? JOG : MANUAL_RUN;
        target = static_cast<End_t>(command[3] - '0');
    }
    else
    {
        server.send(400, "text/plain", "Unknown command");
        return;
    }
    owner = key;
    last_contact = now;
    message = OPERATING;
    MotionPoll(now);
    server.send(204, "text/plain", "");
}

//==========================================================================================
// Веб-пульт
//——————————————————————————————————————————————————————————————————————————————————————————

static const char PAGE[] PROGMEM = R"WC2PAGE(
<!doctype html>
<html lang="ru">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="theme-color" content="#183c33">
<title>Окно · WC2</title>
<style>
:root{color-scheme:light;--text:#183129;--muted:#4b6258;--green:#22614c;--line:#d5dfd6;font:16px system-ui,sans-serif}
*{box-sizing:border-box}
body{margin:0;background:#f3f5ec;color:var(--text);min-height:100vh}
main{width:min(100% - 32px,690px);margin:0 auto;padding:24px 0 42px}
header{display:flex;align-items:center;justify-content:space-between;gap:12px;margin:0 0 13px}
.brand{font-weight:760;letter-spacing:.08em}.connection{font-size:.86rem;color:var(--muted);display:flex;align-items:center;gap:7px}
.connection:before{content:"";height:8px;width:8px;border-radius:50%;background:#a27436}.connection[data-online="1"]:before{background:#31855a}
.hero{background:#183c33;color:#f8fbf2;border-radius:26px;padding:24px;min-height:205px;display:grid;grid-template-columns:1fr auto;align-items:center;gap:12px}
h1{font-size:clamp(1.7rem,6.6vw,2.7rem);line-height:1.04;letter-spacing:-.05em;margin:6px 0 10px}
.hero small,.hero p{color:#d8e6d9}.hero p{margin:0;font-size:.95rem}
.window{width:clamp(76px,24vw,150px);aspect-ratio:1/1;border:3px solid #d5ebd7;border-radius:11px;padding:7px;perspective:220px}
.pane{width:100%;height:100%;border:2px solid #a9d2b2;border-radius:4px;background:linear-gradient(145deg,#467d64,#2d5d4c);transform-origin:left center;transition:transform .35s ease,opacity .2s}
.pane:after{content:"";position:absolute;right:9px;top:43%;width:4px;height:20%;border-radius:8px;background:#d5ebd7}
.pane{position:relative}.window[data-state="open"] .pane{transform:rotateY(-38deg)}
.window[data-state="between"] .pane{transform:rotateY(-15deg)}
.window[data-state="unknown"] .pane{opacity:.42}
.progress{margin:0 8px;height:3px;overflow:hidden;border-radius:4px}
.progress[data-moving="1"]:after{content:"";display:block;width:40%;height:100%;background:#558f69;animation:travel 1.15s ease infinite alternate}
@keyframes travel{to{transform:translateX(150%)}}
.controls{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:9px}.controls{margin-top:12px}
button{font:inherit;font-weight:680;min-height:48px;padding:10px 8px;border-radius:12px;border:1px solid var(--line);background:#fff;color:var(--text);cursor:pointer}
button:focus-visible,summary:focus-visible{outline:2px solid #14644c;outline-offset:3px}
button:disabled{opacity:.49;cursor:default}
.primary{background:var(--green);border-color:var(--green);color:white}
.stop{grid-column:1/-1;color:#84251e;border-color:#deb5ae;background:#fff2ee}
.message{margin:12px 0;min-height:1.4em;font-size:.92rem;color:var(--muted)}
.drives{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(255px,100%),1fr));gap:9px;margin:12px 0}
.drive{padding:12px;border:1px solid var(--line);border-radius:14px;background:#fbfcf8}
.drive h2{margin:0;font-size:1.08rem}.drive p{font-size:.84rem;color:var(--muted);margin:4px 0 0}
.drive button{font-size:.89rem}
details{margin-top:9px;border:1px solid var(--line);border-radius:14px;background:#fbfcf8;padding:12px 14px}
summary{font-weight:720;cursor:pointer}details p{font-size:.9rem;line-height:1.5;color:var(--muted)}
.sensors{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:8px;margin:13px 0 0}
.sensors div{border-radius:8px;background:#edf2eb;padding:8px}.sensors dt{font-size:.79rem;color:var(--muted)}.sensors dd{margin:2px 0 0;font-weight:650;font-size:.9rem}
.config{width:100%;margin-top:10px}
.direction{display:grid;gap:4px;margin-top:8px;font-size:.84rem;color:var(--muted)}
select{width:100%;min-height:44px;background:white;color:var(--text);border:1px solid var(--line);border-radius:8px;padding:4px 8px;font:inherit}
.captures{margin-top:8px}.captures button{font-size:.87rem}.captures button[data-saved="1"]{border-color:#6b9b7e;background:#e7f2e7}
[hidden]{display:none!important}
@media(max-width:365px){main{width:calc(100% - 20px)}.hero{padding:16px;min-height:165px}}
@media(prefers-reduced-motion:reduce){*,*::after{animation:none!important;transition:none!important}}
</style>
</head>
<body>
<main>
<header><span class="brand">WC2</span><span class="connection" id="link" data-online="0">Подключение…</span></header>
<section class="hero" aria-label="Состояние окна">
 <div><small>Положение окна</small><h1 id="position">Ожидаю данные</h1><p id="handle">Ручка · —</p></div>
 <div class="window" id="window" data-state="unknown" aria-hidden="true"><div class="pane"></div></div>
</section>
<div class="progress" id="progress" aria-hidden="true"></div>
<div class="controls"><button class="stop" data-cmd="stop">Стоп</button></div>
<p class="message" id="message" role="status">Подключение к контроллеру…</p>
<details open>
 <summary>Автоход створки</summary>
 <p>Перед автоходом отоприте ручку. Направление открытия можно определить коротким импульсом.</p>
 <label class="direction">Датчик «Открыто»
  <select id="open-hall"><option value="">Выбери</option><option value="0">D1</option><option value="1">D2</option></select>
 </label>
 <div id="closed-hall">Датчик «Закрыто» · —</div>
 <label class="direction">Выход мотора для открытия
  <select id="open-motor"><option value="">Выбери</option><option value="0">D5</option><option value="1">D6</option></select>
 </label>
 <button class="config" data-cmd="sash-setup" disabled>Сохранить назначение</button>
 <div class="controls">
  <button class="primary" data-cmd="sash-open" disabled>Открыть</button>
  <button data-cmd="sash-close" disabled>Закрыть</button>
  <button class="stop" data-cmd="stop">Стоп</button>
 </div>
</details>
<details open>
 <summary>Управление с браслета</summary>
 <p id="bracelet-status">Ожидаю данные…</p>
 <button id="bracelet" data-cmd="bracelet-on" disabled>Включить приём</button>
</details>
<details open>
 <summary>Ручное управление</summary>
 <p>«Пуск» без ограничения по времени. «Стоп» прерывает движение, импульс длится 160 мс. Подходи к упорам короткими импульсами.</p>
 <div class="drives">
  <section class="drive" aria-labelledby="manual-sash-title">
   <h2 id="manual-sash-title">Створка</h2>
   <label class="direction">Направление
    <select id="dir0"><option value="0">1 · D5</option><option value="1">2 · D6</option></select>
   </label>
   <div class="controls">
    <button data-cmd="run" data-manual="0" disabled>Пуск</button>
    <button data-cmd="jog" data-manual="0" disabled>Импульс</button>
    <button class="stop" data-cmd="stop">Стоп</button>
   </div>
  </section>
  <section class="drive" aria-labelledby="manual-handle-title">
   <h2 id="manual-handle-title">Ручка</h2>
   <label class="direction">Направление
    <select id="dir1"><option value="0">1 · D7</option><option value="1">2 · D8</option></select>
   </label>
   <div class="controls">
    <button data-cmd="run" data-manual="1" disabled>Пуск</button>
    <button data-cmd="jog" data-manual="1" disabled>Импульс</button>
    <button class="stop" data-cmd="stop">Стоп</button>
   </div>
  </section>
 </div>
</details>
<details open>
 <summary>Датчики Холла</summary>
 <dl class="sensors">
  <div><dt id="label0">D1</dt><dd id="h0">—</dd></div>
  <div><dt id="label1">D2</dt><dd id="h1">—</dd></div>
  <div><dt id="label2">D0</dt><dd id="h2">—</dd></div>
  <div><dt id="label3">A0</dt><dd id="h3">—</dd></div>
 </dl>
</details>
</main>
<script>
const $ = s => document.querySelector(s);
const buttons = [...document.querySelectorAll('[data-cmd]')];
const key = (crypto.getRandomValues(new Uint32Array(1))[0] || 1).toString(16);
const baseHeaders = {'X-WC2':'panel'};
const labels = ['Свободен','Сработал','Проверь уровень'];
const inputs = ['D1','D2','D0','A0'];
const ends = ['Створка открыта','Створка закрыта','Ручка отперта','Ручка заперта'];
const stages = ['Открываю створку','Закрываю створку','Отпираю ручку','Запираю ручку'];
const messages = ['Готово к управлению','Привод в работе','Положение достигнуто','Остановлено',
 'Проверь датчики створки D1 и D2','Остановлено: потеря связи',
 'Остановлено: задержка контроллера','Импульс завершён'];
let status = null;
let pending = false;
let stopQueued = false;
let generation = 0;
let error = '';
let setupShown = false;
let setupDirty = false;

function render() {
 const s = status;
 const e = $('#link');
 e.dataset.online = s ? '1' : '0';
 e.textContent = s ? 'На связи' : 'Нет связи';
 const h = s && s.hall;
 const sash = h && h[0]===1 && h[1]===0 ? 'open'
  : h && h[0]===0 && h[1]===1 ? 'closed'
  : h && h[0]===0 && h[1]===0 ? 'between' : 'unknown';
 $('#window').dataset.state = sash;
 $('#position').textContent = {open:'Открыто',closed:'Закрыто',between:'Между упорами',
  unknown: s && !s.configured ? 'Выбери датчики створки' : 'Положение неизвестно'}[sash];
 $('#handle').textContent = 'Ручка · ' + (s && s.handleCalibrated && h[2]===1 && h[3]===0 ? 'отперта'
  : s && s.handleCalibrated && h[2]===0 && h[3]===1 ? 'заперта' : 'см. D0 и A0');
 $('#progress').dataset.moving = s && s.moving ? '1' : '0';
 const motion = s && s.manual
  ? (s.manual===1 ? 'Импульс' : 'Ручной пуск') + (s.target<2 ? ' створки' : ' ручки')
  : s && stages[s.target];
 $('#message').textContent = error || (!s ? 'Подключись к Wi-Fi WC2-Window.'
  : s.moving ? motion : s.message ? messages[s.message]
  : !s.configured ? 'Выбери датчик и направление открытия.' : messages[0]);

 for (let i=0;i<4;i++) {
  const role = s && (i<2 ? s.configured : s.handleCalibrated);
  const swap = role ? (i<2 ? s.openHall : s.handleSwap) : 0;
  $('#label'+i).textContent = inputs[i] + (role ? ' · '+ends[i ^ swap] : '');
  $('#h'+i).textContent = s ? labels[s.raw[i]]+(i===3 ? ' · '+s.a0 : '') : '—';
 }
 if (s && !setupShown) {
  setupShown = true;
  if (s.configured) {
   $('#open-hall').value = String(s.openHall);
   $('#open-motor').value = String(s.openMotor);
  }
 }
 const hall = $('#open-hall').value;
 const motor = $('#open-motor').value;
 $('#closed-hall').textContent = 'Датчик «Закрыто» · ' + (hall==='' ? '—' : hall==='0' ? 'D2' : 'D1');
 const enabled = !!(s && s.armed);
 $('#bracelet-status').textContent = !s ? 'Ожидаю данные…'
  : enabled ? 'Приём включён' : 'Приём выключен';
 $('#bracelet').dataset.cmd = enabled ? 'bracelet-off' : 'bracelet-on';
 $('#bracelet').textContent = enabled ? 'Выключить приём' : 'Включить приём';

 for (const b of buttons) {
  const cmd = b.dataset.cmd;
  if (cmd==='stop') { b.disabled = false; continue; }
  if (cmd==='bracelet-off') { b.disabled = !s || pending; continue; }
  let blocked = !s || pending || !!s.moving;
  if (!blocked && cmd==='sash-setup') blocked = hall==='' || motor==='';
  if (!blocked && (cmd==='sash-open' || cmd==='sash-close'))
   blocked = !s.configured || !s.healthy || setupDirty;
  b.disabled = blocked;
 }
}

async function request(path, options={}) {
 const controller = new AbortController();
 const timeout = setTimeout(()=>controller.abort(), 950);
 try {
  return await fetch(path, {cache:'no-store', ...options, headers:baseHeaders, signal:controller.signal});
 } finally {
  clearTimeout(timeout);
 }
}

async function readStatus() {
 const response = await request('/api/status'+(document.hidden ? '' : '?key='+key));
 if (!response.ok) throw Error();
 return response.json();
}

async function poll() {
 const ticket = generation;
 try {
  const sample = await readStatus();
  if (ticket===generation && !pending) { status = sample; render(); }
 } catch {
  if (ticket===generation && !pending) { status = null; render(); }
 } finally {
  setTimeout(poll, 340);
 }
}

function send(cmd, keepalive=false) {
 const params = new URLSearchParams({do:cmd,key});
 if (cmd==='sash-setup') {
  params.set('hall',$('#open-hall').value);
  params.set('motor',$('#open-motor').value);
 }
 const url = '/api/cmd?'+params;
 return keepalive
  ? fetch(url,{method:'POST',headers:baseHeaders,keepalive:true})
  : request(url,{method:'POST'});
}

async function command(cmd) {
 if (pending) {
  if (cmd==='stop') {
   stopQueued = true;
   send('stop').catch(()=>{});
  }
  return;
 }
 pending = true;
 generation++;
 error = '';
 render();
 try {
  const response = await send(cmd);
  if (!response.ok) error = await response.text();
  else {
   if (cmd==='sash-setup') { setupDirty = false; setupShown = false; }
   if (!stopQueued) status = await readStatus();
  }
 } catch {
  error = 'Команда не подтверждена. Проверь связь и состояние окна.';
 } finally {
  pending = false;
  generation++;
  if (stopQueued) {
   stopQueued = false;
   void command('stop');
  } else render();
 }
}

for (const b of buttons) b.addEventListener('click',()=>{
 const axis = b.dataset.manual;
 const cmd = axis===undefined ? b.dataset.cmd : b.dataset.cmd+(Number(axis)*2+Number($('#dir'+axis).value));
 void command(cmd);
});
for (const id of ['#open-hall','#open-motor']) $(id).addEventListener('change',()=>{
 setupDirty = true;
 render();
});
document.addEventListener('visibilitychange',()=>{
 if (document.hidden) {
  if (pending) stopQueued = true;
  send('leave',true).catch(()=>{});
 }
});
window.addEventListener('pagehide',()=>send('leave',true).catch(()=>{}));
render();
poll();
</script>
</body>
</html>
)WC2PAGE";

//==========================================================================================

// Поднимает собственную Wi-Fi сеть. При включении все четыре входа драйвера выключены.
void setup()
{
    for (uint8_t pin : MOTOR_OUTPUT)
    {
        digitalWrite(pin, LOW);
        pinMode(pin, OUTPUT);
    }
    OutputsOff();
    pinMode(D1, INPUT);
    pinMode(D2, INPUT);
    pinMode(D0, INPUT);

    EEPROM.begin(sizeof(Calibration_t) + sizeof(SashSetup));
    EEPROM.get(sizeof(Calibration_t), sash_setup);
    EEPROM.get(0, calibration);
    if (!SashConfigured() && ValidCalibration(calibration))
        sash_setup = {SASH_MAGIC, uint8_t(calibration.flags & SWAP_SASH_HALLS),
                      uint8_t(bool(calibration.flags & REVERSE_SASH_MOTOR))};
    if (!ValidCalibration(calibration))
        calibration = Calibration_t{};

    last_loop = last_off = millis();
    guard.attach_ms(20, GuardTick);

    WiFi.persistent(false);
    WiFi.mode(WIFI_AP);
    if (!WiFi.softAP(WIFI_NAME, WIFI_PASSWORD))
        return;

    server.collectHeaders("X-WC2");
    server.on("/", HTTP_GET, []() {
        server.sendHeader("Cache-Control", "no-store");
        server.send_P(200, PSTR("text/html; charset=utf-8"), PAGE);
    });
    server.on("/api/status", HTTP_GET, SendStatus);
    server.on("/api/cmd", HTTP_POST, ReceiveCommand);
    server.begin();
}

// Проверяет Холлы и обновляет привод между запросами пульта.
void loop()
{
    const uint32_t now = millis();
    SampleHalls(now);
    MotionPoll(now);
    server.handleClient();
    delay(1);
}
