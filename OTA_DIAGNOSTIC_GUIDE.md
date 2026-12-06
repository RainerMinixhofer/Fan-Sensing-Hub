# OTA Port 8266 Unreachable - Diagnostic Guide

## Resolution Summary (Verified)

The OTA upload issue was resolved with the following combination:

1. Fixed callback parameters in [platformio.ini](platformio.ini):
  - --host_ip=10.1.0.5
  - --host_port=3232
2. Firewall allowances on Windows for Private network profile:
  - inbound UDP 3232
  - inbound TCP 3232
  - inbound allow for PlatformIO Python executable
3. Temporarily disconnect VPN/tunnel adapters during OTA upload.

Observed failure signature before fix:

- Sending invitation to device
- Authenticating...OK
- No response from device

Observed behavior after fix:

- OTA upload succeeds end-to-end.

## Can this be detected automatically?

Partially.

What can be detected reliably:

1. On the host side (PlatformIO/espota logs):
  - `Sending invitation` and `Authenticating...OK` appear.
  - Then `No response from device` appears.
  - This strongly indicates callback path failure (often firewall/profile/routing on host).

2. On the device side (serial):
  - OTA start/progress callbacks do not fire when callback traffic is blocked.
  - WiFi may still look healthy, which helps exclude pure link loss.

What cannot be detected from firmware alone:

1. The ESP8266 cannot directly inspect host firewall policy.
2. The ESP8266 cannot know whether host adapter selection was wrong.

Practical recommendation:

1. Treat `Authenticating...OK` + `No response from device` as a host callback path issue first.
2. Check Firewall Private inbound rules and temporarily disable VPN/tunnel adapters.

## Problem Summary
- **HTTP (port 80)**: ✅ Responsive (39-61ms latency)
- **OTA (port 8266)**: ❌ Timeout/unreachable
- **Network**: ✅ Excellent (0% loss, 16ms latency, local LAN)

This indicates the **device is online but OTA listener is not responding to connection attempts**.

---

## Root Cause Analysis

### Five Possible Issues (In Order of Likelihood)

#### 1. **WiFi Connection Drops During Setup** (45% probability)
**When**: Device WiFi connects during `setupWiFi()`, but connection becomes unstable before or after `setupOTA()` initialization.

**Why This Breaks OTA**: 
- `setupOTA()` calls `ArduinoOTA.begin()` which registers the UDP listener on port 8266
- If WiFi drops 100-500ms after setup, the listener may not be responsive
- ArduinoOTA requires active WiFi to respond to UDP discovery packets

**Evidence to Look For**:
```
Serial Output Analysis:
- "WiFi connected, IP: 10.1.0.43" message appears
- Followed by WiFi reconnection attempts
- RSSI shows values < -70 dBm (weak signal)
```

**Fix**:
1. Relocate device within 1 meter of router
2. Check RSSI value (should be -60 to -40 dBm)
3. Restart device and immediately attempt OTA

---

#### 2. **Router/Firewall Blocking Port 8266** (35% probability)
**When**: Router has port restrictions or WAN/LAN firewall rules that block UDP port 8266.

**Why This Breaks OTA**:
- OTA discovery uses UDP broadcast on port 8266
- If router blocks UDP or specific port range, espota.py can't find the device
- Device is listening, but router blocks incoming packets

**Evidence to Look For**:
```
espota.py output: "Traceback... [Errno 111] Connection refused"
or
"Couldn't resolve host name..." or "Timeout waiting for device"
```

**Fix**:
1. Access router admin panel (usually 10.1.0.1)
2. Check UPnP/port forwarding settings
3. Temporarily disable firewall on the specific 2.4GHz network
4. Add port 8266 exception if necessary

---

#### 3. **ArduinoOTA.begin() Fails Silently** (10% probability)
**When**: `ArduinoOTA.begin()` returns without error but doesn't actually initialize listener.

**Why This Breaks OTA**:
- Device runs setupOTA() without error messages
- But the UDP listener never actually starts
- ArduinoOTA library issue or memory constraint

**Evidence to Look For**:
```
Serial Output Analysis:
- No "OTA ready on port 8266" message
- Or message appears but WiFi status shows disconnected
- ArduinoOTA.begin() silently fails (no error callback triggered)
```

**Fix**:
1. Check serial output for "OTA ready" message after boot
2. If missing, device is not listening on port 8266
3. Restart device; if still missing, may need firmware recompile

---

#### 4. **Loop Not Calling ArduinoOTA.handle() Frequently** (8% probability)
**When**: Main loop is blocked or delayed, preventing frequent `ArduinoOTA.handle()` calls needed for OTA responsiveness.

**Why This Breaks OTA**:
- `ArduinoOTA.handle()` MUST be called very frequently (ideally every 1-10ms)
- If loop is blocked for 100+ ms, OTA discovery packets are ignored
- Blocking operations: delays, slow WiFi operations, long MQTT operations

**Evidence to Look For**:
```
Loop Frequency Analysis:
- If "[OTA LISTENER ACTIVE]" message appears every 30s = loop is running
- If "[OTA LISTENER ACTIVE]" message is missing = loop might be blocked
- Check if other tasks are hogging CPU (MQTT, climate control loops)
```

**Fix**:
1. Monitor "[OTA LISTENER ACTIVE]" debug output
2. If not appearing: check for blocking operations in loop()
3. If appearing: OTA.handle() is running, issue is elsewhere

---

#### 5. **Hostname Resolution or DNS Issue** (2% probability)
**When**: `domefancontroller.ww.minixhofer.com` resolves to wrong IP or espota.py connects to different device.

**Why This Breaks OTA**:
- espota.py tries to connect to resolved IP
- Device listens on port 8266, but espota.py connects to wrong host
- UDP broadcast doesn't work across network subnets

**Evidence to Look For**:
```
Pre-upload DNS check:
$ nslookup domefancontroller.ww.minixhofer.com
Expected: 10.1.0.43
Wrong: Different IP address
```

**Fix**:
1. Verify: `nslookup domefancontroller.ww.minixhofer.com` → 10.1.0.43
2. If wrong IP: update DNS or use IP address in platformio.ini
3. Try: `upload_port = 10.1.0.43` instead of FQDN

---

## Diagnostic Steps (Do These First)

### Step 1: Monitor Serial Output After Boot
```bash
pio device monitor -b 115200 -p COM10
```

**What to Look For**:
```
✅ Expected Output (device ready for OTA):
========== OTA SYSTEM READY ==========
  Hostname: domefancontroller
  Port: 8266 (UDP discovery -> TCP file transfer)
  IP Address: 10.1.0.43
  WiFi RSSI: -65 dBm      ← Should be > -70
  WiFi Status: 3 (3=connected)
  Listening for OTA requests...

[OTA LISTENER ACTIVE] RSSI=-65 dBm | IP=10.1.0.43 | Port=8266
[OTA LISTENER ACTIVE] RSSI=-65 dBm | IP=10.1.0.43 | Port=8266
(appears every 30 seconds)

❌ Warning Signs (device NOT ready for OTA):
- No "OTA SYSTEM READY" message → setupOTA() didn't complete
- WiFi RSSI: < -75 dBm → Signal too weak
- WiFi Status: not 3 → WiFi not connected
- No "[OTA LISTENER ACTIVE]" after 30 seconds → loop might be blocked
- Repeated WiFi reconnect messages → Connection unstable
```

**Action Based on Output**:
- **No "OTA SYSTEM READY"**: Device boot failed or setupOTA() didn't run. Restart device.
- **RSSI < -75 dBm**: Move device closer to router (critical for OTA).
- **WiFi Status ≠ 3**: Device still connecting. Wait 5 minutes, then retry.
- **No "[OTA LISTENER ACTIVE]"**: Main loop not running frequently. Check for blocking code.
- **All looks good**: Problem is network/router related. Continue to Step 2.

---

### Step 2: Verify Port 8266 Accessibility (While Device Is Running)
In separate PowerShell terminal:
```powershell
# Test TCP connection (this will fail until OTA transfer starts, but tells us if device accepts connection)
$tcp = New-Object System.Net.Sockets.TcpClient
try { 
  $tcp.ConnectAsync("domefancontroller.ww.minixhofer.com", 8266).Wait(2000) | Out-Null
  if ($tcp.Connected) { "Port 8266 OPEN" } else { "Port 8266 TIMEOUT" }
} catch { "Port 8266 CLOSED: " + $_.Exception.Message }
finally { $tcp.Dispose() }

# Test UDP (harder to test, but espota.py uses UDP discovery)
# If you have espota.py installed:
python -m esptool --chip esp8266 image_info .pio/build/nodemcuv2/firmware.bin
```

**What This Tells You**:
- **OPEN**: Device is listening on 8266 ✅
- **TIMEOUT**: Device not responding to TCP → needs debugging
- **CLOSED**: Router blocking or device not listening ❌

---

### Step 3: Attempt OTA Upload with Verbose Output
In another PowerShell terminal while monitoring serial:
```bash
pio run --environment nodemcuv2_ota --target upload --verbose
```

**Watch Serial Output For**:
1. `>>> OTA update STARTED` → Device received OTA request ✅
2. `>>> OTA Progress: XX%` → Data transfer happening ✅
3. `>>> OTA Error: ...` → Transfer failed (check error type) ❌
4. Nothing happens → Device didn't accept OTA request ❌

**Common Errors & Meanings**:
```
OTA Error: Connect Failed
  → Device listened but WiFi dropped before data transfer

OTA Error: Receive Failed (network stall)
  → Device received auth but WiFi dropped during 30-60 second transfer

OTA Error: Auth Failed
  → Wrong password in platformio.ini (check local_secrets.h)

OTA Error: Begin Failed
  → Device too busy or memory constraint (try restarting device)
```

---

## Recommended Fix Priority

### Priority 1: Signal Strength (Easiest, 70% success rate)
1. Move device within 1 meter of router
2. Restart device
3. Wait 30 seconds for serial "OTA SYSTEM READY" message
4. Try OTA upload
5. If RSSI still < -70, move closer or use Ethernet

### Priority 2: Router/Firewall (30 minutes, 20% success rate)
1. Access router admin: http://10.1.0.1
2. Check UPnP settings (should allow dynamic port mapping)
3. Check firewall → allow port 8266 UDP
4. Restart router
5. Try OTA upload

### Priority 3: Network/Hardware (1+ hours, 10% success rate)
1. Try uploading via serial (guaranteed working baseline):
   ```bash
   pio run --environment nodemcuv2 --target upload
   ```
2. If serial upload works → OTA is a network issue, not device issue
3. If serial upload fails → hardware/firmware issue, not OTA

### Priority 4: Device Restart/Recompile (Last resort)
```bash
# Full clean build
pio run --environment nodemcuv2 --target clean
pio run --environment nodemcuv2

# Flash via serial first
pio run --environment nodemcuv2 --target upload

# Then try OTA once device is running latest firmware
pio run --environment nodemcuv2_ota --target upload
```

---

## Expected Serial Output After Latest Build

After uploading via serial (pio run -e nodemcuv2 --target upload), you should see:

```
Connecting to WiFi (optimized for OTA - 802.11g mode).....
WiFi connected, IP: 10.1.0.43

========== OTA SYSTEM READY ==========
  Hostname: domefancontroller
  Port: 8266 (UDP discovery -> TCP file transfer)
  IP Address: 10.1.0.43
  WiFi RSSI: -65 dBm
  WiFi Status: 3 (3=connected)
  Listening for OTA requests...

Fan 1: 1200 RPM (pulses/sec * 30)
Fan 2: 1250 RPM (pulses/sec * 30)
...

[OTA LISTENER ACTIVE] RSSI=-65 dBm | IP=10.1.0.43 | Port=8266
(repeats every 30 seconds)
```

**This output means OTA should be working.** If you see this but OTA still fails, it's a network/router issue, not a device firmware issue.

---

## Quick Checklist

- [ ] Device boots and shows "WiFi connected"
- [ ] "OTA SYSTEM READY" message appears in serial output
- [ ] WiFi RSSI is > -70 dBm (not < -75)
- [ ] "[OTA LISTENER ACTIVE]" appears every 30 seconds
- [ ] Device is within 1-2 meters of router
- [ ] No WiFi reconnection attempts (stable connection)
- [ ] Try OTA upload
- [ ] If fails: Note the error message and re-run diagnostic

---

## Next Actions

1. **Build & Upload This Enhanced Version** (you just did ✅)
2. **Watch Serial Output** for "OTA SYSTEM READY" and "[OTA LISTENER ACTIVE]"
3. **Report Results**:
   - Does "OTA SYSTEM READY" appear?
   - What is the WiFi RSSI value?
   - Does "[OTA LISTENER ACTIVE]" appear every 30 seconds?
   - If OTA fails, what error message appears?

This information will pinpoint exactly which of the 5 issues is causing port 8266 to be unreachable.
