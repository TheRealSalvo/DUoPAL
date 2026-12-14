#!/bin/bash
# From the Robotics Lab course ros2_docker_scripts. Modified 2026 by Salvatore Attanasio (DUoPAL).
# Set DETACH=1 to start the container in background (e.g. for docker exec from an agent).

if [[ ( $@ == "--help") ||  $@ == "-h" ]]
then
	echo "Usage: [DETACH=1] $0 [IMAGE_NAME] [CONTAINER_NAME] [FOLDER_NAME]"
else
	if [[ ($# -eq 0 ) ]]
	then
		echo "No arguments specified, using wizard mode!"

		echo "Select the docker image ..."

		images_nr=$(docker image ls -a | wc -l)
		if [[ $images_nr == 1 ]]
		then
			echo "[ERROR] No docker images available, exiting..."
			exit 0
		fi

		i=1
		for c in $(docker image ls -a --format '{{.Repository}}')
		do
			echo $i $c
			i=$(( $i + 1 ))
		done

		read image_index
		i=1
		valid_index=0
		for c in $(docker image ls -a --format '{{.Repository}}')
		do
			if [[ $i -eq $image_index ]]
			then
				img_name=$c
				valid_index=1
			fi
			i=$(( $i + 1 ))
		done
		if [[ $valid_index -eq 0 ]]
		then
			echo "[ERROR] Index not valid, exiting ..."
			exit 0
		fi

		echo "You selected the docker image:" $img_name

		echo "Enter the container name ... [IMG_NAME_cont]"
		read container_name
		if [[ ($container_name == "") ]]
		then
			cont_name=$img_name"_cont"
		else
			cont_name=$container_name
		fi
		echo "The container name is:" $cont_name

		echo "Enter the folder name ... [duopal_ws]"
		read folder_name
		if [[ ($folder_name == "") ]]
		then
			fold_name="duopal_ws"
		else
			fold_name=$folder_name
		fi
		echo "The folder name is:" $fold_name

	else
		img_name=$1
		cont_name=$2
		fold_name=${3:-duopal_ws}
	fi

	if [ ! -d /home/$USER/$fold_name ]
	then
		echo "[WARNING] devel folder doesn't exists, creating a new one"
		mkdir -p /home/$USER/$fold_name
	fi

	if [[ $DETACH == "1" ]]
	then
		run_mode="-dit"
	else
		run_mode="-it"
	fi

	xhost +local:root
	docker run --privileged --rm $run_mode --name=$cont_name --net=host --ipc=host --env="DISPLAY=$DISPLAY" --volume="/tmp/.X11-unix:/tmp/.X11-unix:ro" --volume=/home/$USER/$fold_name:/home/user/duopal_ws $img_name
	if [[ $DETACH != "1" ]]
	then
		xhost -local:root
	fi
fi
