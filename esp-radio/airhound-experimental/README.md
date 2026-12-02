# Experimental AirHound ESP32 HCI ingress patch

This branch is a downstream experiment based on esp-hal commit `c8080c31e98f51730d66a664da79ba6d584094d4`. It contains the independently reviewed AirHound ESP32 BTDM receive-queue patch. It is not a release, an upstream submission, or a hardware-readiness claim.

The source-lock file records the reviewed patch digest and exact before/after hashes of the four changed source files. All other upstream source is unchanged. Existing upstream licensing applies.

The ESP32 receive callback uses a bounded FIFO arena reserved fallibly in INTERNAL memory before callback registration. Valid legacy advertising reports can be rejected under pressure with explicit host-queue counters; all extended reports and control/ACL traffic are protected. Protected overflow and malformed framing produce a sticky terminal transport error. The application must handle both `IngressMemory` initialization failure and `RxIngress` transport failure without panic or unbounded retries. Other chips retain their upstream queue implementation.

The dependency-free queue tests cover deterministic saturation, control ordering, malformed packets, partial reads, ring wrap, allocation failure, arena reuse, and mixed read-mode failure (11 tests). Integrated AirHound builds compiled for ESP32/M5 and ESP32-S3/XIAO. The M5 candidate retained 7308 startup-stack bytes against the unchanged 7168 minimum. Its queue payload is 2168 bytes, plus a four-byte allocator header and allocator rounding. Runtime heap headroom, physical capture continuity, and button/UART responsiveness remain hardware acceptance gates. Host queue rejection counters do not measure RF loss. The upstream transmit busy wait is unchanged.

Publication of this experimental branch does not change AirHound production dependency pins. No upstream pull request has been opened.
