#!/bin/sh

export WEBOTS_HOME=/usr/local/webots

export PYTHONPATH=${WEBOTS_HOME}/lib/controller/python

export WEBOTS_CONTROLLER_URL=tcp://192.168.100.1:1234/Erebus_Bot
#export WEBOTS_CONTROLLER_URL=tcp://192.168.0.129:1234/Erebus_Bot

#python3.11 program.py
python3 program.py