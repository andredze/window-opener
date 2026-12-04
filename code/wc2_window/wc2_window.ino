// WC2 · WeMos D1 mini / ESP8266 · веб-пульт открывателя.
// Прошей WeMos отдельно от макетки. После прошивки отключи USB.
// Подключись к Wi-Fi WC2-Window и открой http://192.168.4.1.
#include <Arduino.h>
#include <ESP8266WebServer.h>
#include <ESP8266WiFi.h>
#include <Ticker.h>

//==========================================================================================
// Настройки
//——————————————————————————————————————————————————————————————————————————————————————————

constexpr char WIFI_NAME[] = "WC2-Window";
constexpr char WIFI_PASSWORD[] = "WindowWC2-26";

// По умолчанию D5 открывает створку, D7 отпирает ручку.
// Если фактическое движение обратное, поменяй соответствующий false на true.
constexpr bool REVERSE_SASH = false;
constexpr bool REVERSE_HANDLE = false;

// Стартовые ограничения. После замеров выставь время хода с небольшим запасом.
constexpr uint32_t SASH_MAX_MS = 12000;
constexpr uint32_t HANDLE_MAX_MS = 5000;
constexpr uint32_t JOG_MS = 160;
constexpr uint32_t MOTOR_PAUSE_MS = 350;
constexpr uint32_t LINK_TIMEOUT_MS = 2200;
constexpr uint32_t LOOP_TIMEOUT_MS = 180;
constexpr uint32_t HALL_SETTLE_MS = 24;
constexpr uint32_t HALL_SAMPLE_MS = 8;
constexpr uint32_t BOOT_SETTLE_MS = 220;
constexpr int A0_ACTIVE_MAX = 100;
constexpr int A0_FREE_MIN = 170;
constexpr int A0_FREE_MAX = 360;

enum End_t : uint8_t { SASH_OPEN, SASH_CLOSED, HANDLE_UNLOCKED, HANDLE_LOCKED, NO_END };
enum Hall_t : uint8_t { FREE, ACTIVE, UNCERTAIN };
enum Goal_t : uint8_t { NO_GOAL, OPEN_WINDOW, CLOSE_WINDOW, SINGLE_AXIS, JOG };
enum Message_t : uint8_t
{
    READY, OPERATING, DONE, STOPPED, SENSOR_ERROR, INTERLOCK, TIMEOUT,
    LINK_LOST, LOOP_STALLED, JOG_DONE
};

struct HallInput_t
{
    Hall_t raw = UNCERTAIN;
    Hall_t stable = UNCERTAIN;
    uint32_t changed = 0;
};

static const uint8_t MOTOR_OUTPUT[] = {
    REVERSE_SASH ? D6 : D5, REVERSE_SASH ? D5 : D6,
    REVERSE_HANDLE ? D8 : D7, REVERSE_HANDLE ? D7 : D8
};

static ESP8266WebServer server(80);
static Ticker guard;
static HallInput_t halls[4];
static uint16_t a0 = 0;
static uint32_t boot_at = 0;
static uint32_t sampled_at = 0;
static uint32_t last_off = 0;
static bool armed = false;
static Goal_t goal = NO_GOAL;
static End_t target = NO_END;
static End_t next_target = NO_END;
static Message_t message = READY;
static uint32_t owner = 0;
static uint32_t started_at = 0;
static volatile uint32_t last_contact = 0;
static volatile uint32_t last_loop = 0;
static volatile bool driving = false;
static volatile Message_t guard_stop = READY;

//==========================================================================================
// Датчики и привод
//——————————————————————————————————————————————————————————————————————————————————————————

// Читает три цифровых Холла и A0. Принимает состояние после короткого фильтра дребезга.
static void SampleHalls(uint32_t now)
{
    if (now - sampled_at < HALL_SAMPLE_MS)
        return;

    sampled_at = now;
    a0 = analogRead(A0);
    const Hall_t analog = a0 <= A0_ACTIVE_MAX ? ACTIVE :
        (a0 >= A0_FREE_MIN && a0 <= A0_FREE_MAX ? FREE : UNCERTAIN);
    const Hall_t sample[] = {
        digitalRead(D1) == LOW ? ACTIVE : FREE,
        digitalRead(D2) == LOW ? ACTIVE : FREE,
        digitalRead(D0) == LOW ? ACTIVE : FREE,
        analog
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

// Возвращает true, пока каждый датчик читается и пары концевиков согласованы.
static bool HallsHealthy()
{
    for (const HallInput_t& hall : halls)
        if (hall.stable == UNCERTAIN)
            return false;

    return !(halls[SASH_OPEN].stable == ACTIVE && halls[SASH_CLOSED].stable == ACTIVE) &&
           !(halls[HANDLE_UNLOCKED].stable == ACTIVE && halls[HANDLE_LOCKED].stable == ACTIVE);
}

// Створку двигаем с отпертым замком, а ручку только у закрытой створки.
static bool InterlockAllows(End_t end)
{
    return end == SASH_OPEN || end == SASH_CLOSED
        ? halls[HANDLE_UNLOCKED].stable == ACTIVE : halls[SASH_CLOSED].stable == ACTIVE;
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
    target = next_target = NO_END;
    owner = 0;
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
    else if (now - last_loop >= LOOP_TIMEOUT_MS)
        guard_stop = LOOP_STALLED;
    else
        return;
    OutputsOff();
}

// Выполняет один этап, останавливается на целевом Холле и выдерживает паузу между этапами.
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
    if (!HallsHealthy())
    {
        StopMotion(SENSOR_ERROR, now);
        return;
    }
    if (!InterlockAllows(target))
    {
        StopMotion(INTERLOCK, now);
        return;
    }

    if (halls[target].stable == ACTIVE)
    {
        OutputsOff();
        last_off = now;
        if (next_target == NO_END)
            StopMotion(goal == JOG ? JOG_DONE : DONE, now);
        else
        {
            target = next_target;
            next_target = NO_END;
        }
        return;
    }

    if (driving)
    {
        const uint32_t maximum = goal == JOG ? JOG_MS :
            (target == SASH_OPEN || target == SASH_CLOSED ? SASH_MAX_MS : HANDLE_MAX_MS);
        if (now - started_at >= maximum)
            StopMotion(goal == JOG ? JOG_DONE : TIMEOUT, now);
        return;
    }

    if (now - last_off >= MOTOR_PAUSE_MS)
    {
        started_at = now;
        digitalWrite(MOTOR_OUTPUT[target], HIGH);
        driving = true;
    }
}

// Собирает последовательность из текущих показаний концевиков.
static bool PlanMotion(Goal_t requested, End_t end, uint32_t key, uint32_t now)
{
    End_t following = NO_END;
    if (requested == OPEN_WINDOW)
    {
        end = halls[HANDLE_UNLOCKED].stable == ACTIVE ? SASH_OPEN : HANDLE_UNLOCKED;
        following = end == HANDLE_UNLOCKED ? SASH_OPEN : NO_END;
    }
    else if (requested == CLOSE_WINDOW)
    {
        end = halls[SASH_CLOSED].stable == ACTIVE ? HANDLE_LOCKED : SASH_CLOSED;
        following = end == SASH_CLOSED ? HANDLE_LOCKED : NO_END;
    }
    if (end == NO_END || !InterlockAllows(end))
        return false;

    goal = requested;
    target = end;
    next_target = following;
    owner = key;
    last_contact = now;
    message = OPERATING;
    MotionPoll(now);
    return true;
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

// Находит концевик для команды, управляющей одним приводом.
static End_t CommandEnd(const String& command)
{
    if (command == "sash-open") return SASH_OPEN;
    if (command == "sash-close") return SASH_CLOSED;
    if (command == "handle-unlock") return HANDLE_UNLOCKED;
    if (command == "handle-lock") return HANDLE_LOCKED;
    return NO_END;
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

    char status[220];
    snprintf(status, sizeof(status),
             "{\"hall\":[%u,%u,%u,%u],\"a0\":%u,\"armed\":%u,"
             "\"moving\":%u,\"target\":%u,\"message\":%u,\"healthy\":%u}",
             unsigned(halls[SASH_OPEN].stable), unsigned(halls[SASH_CLOSED].stable),
             unsigned(halls[HANDLE_UNLOCKED].stable), unsigned(halls[HANDLE_LOCKED].stable),
             unsigned(a0), unsigned(armed), unsigned(goal != NO_GOAL),
             unsigned(target), unsigned(message), unsigned(HallsHealthy()));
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

    SampleHalls(now);
    MotionPoll(now);
    if (goal != NO_GOAL)
    {
        server.send(409, "text/plain; charset=utf-8", "Сначала останови текущее движение.");
        return;
    }
    if (command == "disarm")
    {
        armed = false;
        server.send(204, "text/plain", "");
        return;
    }
    if (now - boot_at < BOOT_SETTLE_MS || !HallsHealthy())
    {
        server.send(409, "text/plain; charset=utf-8", "Проверь показания датчиков Холла.");
        return;
    }
    if (command == "arm")
    {
        armed = true;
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

    Goal_t requested = SINGLE_AXIS;
    End_t end = CommandEnd(command);
    if (command == "open")
        requested = OPEN_WINDOW;
    else if (command == "close")
        requested = CLOSE_WINDOW;
    else if (command.length() == 1 && command[0] >= '0' && command[0] <= '3')
    {
        requested = JOG;
        end = static_cast<End_t>(command[0] - '0');
    }
    else if (end == NO_END)
    {
        server.send(400, "text/plain", "Unknown command");
        return;
    }

    if (requested != JOG && !armed)
    {
        server.send(409, "text/plain; charset=utf-8", "Сначала разреши управление в настройке привода.");
        return;
    }
    if (PlanMotion(requested, end, key, now))
        server.send(204, "text/plain", "");
    else
        server.send(409, "text/plain; charset=utf-8",
                    "Для створки нужна отпертая ручка, для ручки — подтверждённая закрытая створка.");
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
.controls,.pulses{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:9px}.controls{margin-top:12px}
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
.config{width:100%;margin-top:10px}.pulses button{font-size:.87rem}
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
<div class="controls">
 <button class="primary" data-cmd="open" disabled>Открыть</button>
 <button data-cmd="close" disabled>Закрыть и запереть</button>
 <button class="stop" data-cmd="stop" disabled>Стоп</button>
</div>
<p class="message" id="message" role="status">Подключение к контроллеру…</p>
<div class="drives">
 <section class="drive" aria-labelledby="sash-title">
  <h2 id="sash-title">Створка</h2>
  <p>Доступна, когда ручка отперта.</p>
  <div class="controls">
   <button data-cmd="sash-open" data-end="0" disabled>Открыть</button>
   <button data-cmd="sash-close" data-end="1" disabled>Закрыть</button>
   <button class="stop" data-cmd="stop" disabled>Стоп</button>
  </div>
 </section>
 <section class="drive" aria-labelledby="handle-title">
  <h2 id="handle-title">Ручка</h2>
  <p>Доступна, когда створка закрыта.</p>
  <div class="controls">
   <button data-cmd="handle-unlock" data-end="2" disabled>Отпереть</button>
   <button data-cmd="handle-lock" data-end="3" disabled>Запереть</button>
   <button class="stop" data-cmd="stop" disabled>Стоп</button>
  </div>
 </section>
</div>
<details id="setup">
 <summary>Настройка привода</summary>
 <p>Перед разрешением управления проверь датчики и направление короткими импульсами на разгруженном механизме.</p>
 <div class="pulses">
  <button data-cmd="0" disabled>Створка · открыть</button><button data-cmd="1" disabled>Створка · закрыть</button>
  <button data-cmd="2" disabled>Ручка · отпереть</button><button data-cmd="3" disabled>Ручка · запереть</button>
 </div>
 <button class="config" id="arm" data-cmd="arm" disabled>Подтверждаю проверку · разрешить управление</button>
</details>
<details>
 <summary>Датчики Холла</summary>
 <dl class="sensors">
  <div><dt>Створка открыта · D1</dt><dd id="h0">—</dd></div>
  <div><dt>Створка закрыта · D2</dt><dd id="h1">—</dd></div>
  <div><dt>Ручка отперта · D0</dt><dd id="h2">—</dd></div>
  <div><dt>Ручка заперта · A0</dt><dd id="h3">—</dd></div>
 </dl>
</details>
</main>
<script>
const $ = s => document.querySelector(s);
const buttons = [...document.querySelectorAll('[data-cmd]')];
const key = (crypto.getRandomValues(new Uint32Array(1))[0] || 1).toString(16);
const baseHeaders = {'X-WC2':'panel'};
const labels = ['Свободен','Сработал','Проверь уровень'];
const stages = ['Открываю створку','Закрываю створку','Отпираю ручку','Запираю ручку'];
const messages = ['Готово к управлению','Привод в работе','Положение достигнуто','Остановлено',
 'Проверь датчики Холла','Положение створки или ручки изменилось',
 'Остановлено по времени. Концевик не сработал','Остановлено: потеря связи',
 'Остановлено: задержка контроллера','Импульс завершён'];
let status = null;
let pending = false;
let stopQueued = false;
let generation = 0;
let error = '';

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
 $('#position').textContent = {open:'Открыто',closed:'Закрыто',between:'Между упорами',unknown:'Положение неизвестно'}[sash];
 $('#handle').textContent = 'Ручка · ' + (h && h[2]===1 && h[3]===0 ? 'отперта'
  : h && h[2]===0 && h[3]===1 ? 'заперта' : h && h[2]===0 && h[3]===0 ? 'между упорами' : 'нет данных');
 $('#progress').dataset.moving = s && s.moving ? '1' : '0';
 $('#message').textContent = error || (!s ? 'Подключись к Wi-Fi WC2-Window.'
  : s.moving ? stages[s.target] : s.message ? messages[s.message]
  : !s.healthy ? 'Проверь датчики Холла.'
  : !s.armed ? 'Разреши управление в разделе «Настройка привода».' : messages[0]);
 for (let i=0;i<4;i++) $('#h'+i).textContent = h ? labels[h[i]]+(i===3 ? ' · '+s.a0 : '') : '—';
 $('#arm').dataset.cmd = s && s.armed ? 'disarm' : 'arm';
 $('#arm').textContent = s && s.armed ? 'Отключить управление' : 'Подтверждаю проверку · разрешить управление';
 for (const b of buttons) {
  const cmd = b.dataset.cmd;
  if (cmd==='stop') { b.disabled = false; continue; }
  const fullMotion = cmd==='open' || cmd==='close' || b.dataset.end!==undefined;
  const jog = /^[0-3]$/.test(cmd);
  const target = Number(jog ? cmd : b.dataset.end);
  const singleAxis = Number.isInteger(target);
  const permitted = !singleAxis || (h && (target<2 ? h[2]===1 : h[1]===1) && h[target]!==1);
  b.disabled = !s || pending || !!s.moving || (!s.healthy && cmd!=='disarm')
   || (fullMotion && !s.armed) || !permitted;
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
 const url = '/api/cmd?do='+cmd+'&key='+key;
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
  else if (!stopQueued) status = await readStatus();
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

for (const b of buttons) b.addEventListener('click',()=>command(b.dataset.cmd));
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

    boot_at = millis();
    last_loop = last_off = boot_at;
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

// Продолжает движение независимо от обновления страницы.
void loop()
{
    const uint32_t now = millis();
    SampleHalls(now);
    MotionPoll(now);
    server.handleClient();
    delay(1);
}
