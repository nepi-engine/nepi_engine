#!/usr/bin/env python
#
# Copyright (c) 2024 Numurus <https://www.numurus.com>.
#
# This file is part of nepi engine (nepi_engine) repo
# (see https://github.com/nepi-engine/nepi_engine)
#
# License: NEPI Engine repo source-code and NEPI Images that use this source-code
# are licensed under the "Numurus Software License",
# which can be found at: <https://numurus.com/wp-content/uploads/Numurus-Software-License-Terms.pdf>
#
# Redistributions in source code must retain this top-level comment block.
# Plagiarizing this software to sidestep the license obligations is illegal.
#
# Contact Information:
# ====================
# - mailto:nepi@numurus.com
#


# NEPI RUI message encryption.
# rui_key holds a 32-byte AES-256 key as 64 hex chars, generated per RUI build
# by build_nepi_rui.sh and compiled into the RUI bundle as REACT_APP_RUI_KEY.
# Message format (matches Store.js stringEncript): base64(nonce[12] + ciphertext + tag[16])

import base64
import os
import secrets

try:
    from cryptography.hazmat.primitives.ciphers.aead import AESGCM
except ImportError:
    AESGCM = None  # system_mgr must still start; only the admin password stops working

from nepi_sdk import nepi_sdk
logger = nepi_sdk.logger()

RUI_KEY_PATH = '/opt/nepi/nepi_rui/keys/rui_key'  # keep in sync with build_nepi_rui.sh
NONCE_LEN = 12
TAG_LEN = 16


def _load_rui_key():
    if AESGCM is None:
        logger.log_warn("python3 cryptography package missing: admin password cannot be checked")
        return None
    # Read on every call: the key changes with each RUI build, and
    # system_mgr is not necessarily restarted when the RUI is rebuilt.
    try:
        with open(RUI_KEY_PATH, 'r') as f:
            key = bytes.fromhex(f.read().strip())
    except Exception as e:
        logger.log_warn("RUI key not readable at " + RUI_KEY_PATH + ": " + str(e))
        return None
    if len(key) != 32:
        logger.log_warn("RUI key at " + RUI_KEY_PATH + " is not 32 bytes")
        return None
    return key


def create_rui_key():
    os.makedirs(os.path.dirname(RUI_KEY_PATH), exist_ok=True)
    with open(RUI_KEY_PATH, 'w') as f:
        f.write(secrets.token_hex(32))
    return True


def decrypt_rui_msg(msg):
    # Returns the plaintext, or None if it can't be decrypted. Fails closed:
    # an unencrypted or stale-key message is rejected, never passed through.
    key = _load_rui_key()
    if key is None:
        return None
    try:
        raw = base64.b64decode(msg, validate=True)
        if len(raw) <= NONCE_LEN + TAG_LEN:
            return None
        return AESGCM(key).decrypt(raw[:NONCE_LEN], raw[NONCE_LEN:], None).decode('utf-8')
    except Exception:
        # debug, not warn: system_mgr tells the operator to reload the RUI page.
        logger.log_debug("Could not decrypt RUI message (stale RUI page or wrong key?)")
        return None


def encrypt_rui_msg(msg):
    key = _load_rui_key()
    if key is None:
        return None
    nonce = secrets.token_bytes(NONCE_LEN)
    ct = AESGCM(key).encrypt(nonce, msg.encode('utf-8'), None)
    return base64.b64encode(nonce + ct).decode('ascii')