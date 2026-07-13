# Flags used in all the Makefiles.
CC=g++ -g -Wall

UNAME_S := $(shell uname -s)

ifeq ($(UNAME_S),Darwin)
CC=g++ -g -Wall -DGL_SILENCE_DEPRECATION
INCLUDES=
LDFLAGS=-framework GLUT -framework OpenGL
else
INCLUDES=-I/opt/X11/include
LDFLAGS=-L/opt/X11/lib -lglut -lGL -lGLU -lXmu -lXext -lXi -lX11 -lm
endif
