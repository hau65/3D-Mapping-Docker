#!/bin/bash
docker rm -f $(docker ps -aq)
echo "Done"
sleep 1
