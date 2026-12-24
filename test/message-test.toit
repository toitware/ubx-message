// Copyright (C) 2025 Toit contributors.
// Use of this source code is governed by a MIT-style license that can be found
// in the LICENSE file.

import ubx.ubx-message as ubx
import expect show *

main:
  test-byte-array-conversion
  test-message
  test-nav-pvt
  test-nav-status
  test-cfg-prt
  test-cfg-tp5
  test-cfg-nav5
  test-cfg-inf

test-byte-array-conversion:
  // Create any example message, and convert to byte array.
  message-ba-before := (ubx.NavStatus.poll).to-byte-array

  // Use the package to parse the byte array message version back to a message
  // again (using the driver code).
  ubx-message := ubx.Message.from-bytes message-ba-before
  message-ba-after := ubx-message.to-byte-array

  // See that the message came back as expected.
  expect-equals message-ba-before message-ba-after

test-message:
  message := ubx.AckAck.private_ 0x06 0x13

  expect-equals 0x05 message.cls
  expect-equals 0x01 message.id

  bytes := message.to-byte-array
  expect-bytes-equal #[0xb5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x13, 0x21, 0x4A] bytes

  expect-no-throw:
    ubx.Message.from-bytes bytes

  bytes[2] = 0
  expect-throw "INVALID UBX MESSAGE":
    ubx.Message.from-bytes bytes

  // The ACK/NAK stringify was adjusted (in this version of ubx-message package)
  // to include more information.  Therefore, this test adjusted to reflect the
  // the current stringify output.
  expect-equals "UBX-ACK-ACK: {0x06(CFG):0x13(ANT)}" message.stringify

  // Message is still the expected message type.
  expect message is ubx.AckAck

test-nav-pvt:
  pvt-message := ubx.Message ubx.Message.NAV ubx.NavPvt.ID #[]
  expect pvt-message is ubx.NavPvt

test-nav-status:
  // Get values out of class statics.
  msg-nav-type-id/int := ubx.Message.NAV
  msg-nav-status-id/int := ubx.NavStatus.ID
  msg-payload/ByteArray := #[]

  // Construct using generic constructor, using specified types, with empty payload
  status-message := (ubx.Message msg-nav-type-id msg-nav-status-id msg-payload) as ubx.NavStatus

test-cfg-prt:
  // Character length: bits 6-7, parity: bits 9-11, stop bits: bits 12-13.
  message := ubx.CfgPrt.uart --mode=ubx.CfgPrt.MODE-8O2
  expect-equals 0b11 ((message.mode >> 6) & 0b11)     // 8 bits.
  expect-equals 0b001 ((message.mode >> 9) & 0b111)   // Odd parity.
  expect-equals 0b10 ((message.mode >> 12) & 0b11)    // 2 stop bits.

test-cfg-tp5:
  expect-equals #[1] (ubx.CfgTp5.poll --tp-idx=1).payload

  // Active, locked to GNSS, frequency, aligned to the second, rising edge.
  common := 0b0110_1011
  message := ubx.CfgTp5.set
  expect-equals (common | 1 << 7) message.flags  // GPS time grid.
  expect-equals 1 message.freq
  // The duty cycle is in units of 2^-32.
  expect-equals #[0, 0, 0, 0x80] message.payload[16..20]
  expect-equals 500_000_000 message.duty-nano

  message = ubx.CfgTp5.set --use-utc --duty-permille=1000
  expect-equals common message.flags
  expect-equals #[0xff, 0xff, 0xff, 0xff] message.payload[16..20]

  message = ubx.CfgTp5.set --duty-permille=100
  expect-equals 100_000_000 message.duty-nano

test-cfg-nav5:
  message := ubx.CfgNav5.set-basic --dyn=ubx.CfgNav5.DYN-SEA --fix=ubx.CfgNav5.FIX-3D
  expect-equals 0b101 message.mask
  expect-equals 5 message.dyn-model
  expect-equals "SEA" message.dyn-model-text
  expect-equals 2 message.fix-mode

  expect-equals 8 ubx.CfgNav5.DYN-AIR4G

  // An altitude without a mode must not set the invalid mode 0.
  message = ubx.CfgNav5.set-advanced --fixed-alt-cm=100
  expect-equals (1 << 2) message.mask
  expect-equals ubx.CfgNav5.FIX-AUTO message.fix-mode

  expect-equals (1 << 1) (ubx.CfgNav5.set-advanced --min-elev-deg=5).mask
  expect-equals (1 << 3) (ubx.CfgNav5.set-advanced --dr-limit-s=5).mask
  expect-equals (1 << 4) (ubx.CfgNav5.set-advanced --p-dop-x10=250 --p-acc-m=100).mask
  expect-equals (1 << 5) (ubx.CfgNav5.set-advanced --t-dop-x10=250 --t-acc-m=300).mask
  expect-equals (1 << 6) (ubx.CfgNav5.set-advanced --static-hold-thresh-cmps=5).mask
  expect-equals (1 << 7) (ubx.CfgNav5.set-advanced --dgnss-timeout-s=60).mask
  expect-equals (1 << 8) (ubx.CfgNav5.set-advanced --cno-thresh-num-sv=3 --cno-thresh-dbHz=20).mask
  expect-equals (1 << 10) (ubx.CfgNav5.set-advanced --utc-standard=3).mask

test-cfg-inf:
  message := ubx.CfgInf
  message.enable-all
  expect-equals ubx.CfgInf.LEVEL-ALL (message.get-port-level --port=ubx.CfgInf.PORT-UART1)
  message.disable-all --port=ubx.CfgInf.PORT-UART1
  expect-equals ubx.CfgInf.LEVEL-NONE (message.get-port-level --port=ubx.CfgInf.PORT-UART1)
  expect-equals ubx.CfgInf.LEVEL-ALL (message.get-port-level --port=ubx.CfgInf.PORT-USB)
  message.disable-all
  expect-equals ubx.CfgInf.LEVEL-NONE (message.get-port-level --port=ubx.CfgInf.PORT-USB)
