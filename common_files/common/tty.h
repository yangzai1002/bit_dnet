/**
 * @file
 * @brief  Interface to tty handling functions.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef TTY_H
#define TTY_H


#if defined(__cplusplus)
extern "C" {
#endif


/*------------------------------------------------------------------------*
 *  global definitions                                                    *
 *------------------------------------------------------------------------*/

/**
 * Attribute definitions for tty output.
 */
#define TTY_RESET       0
#define TTY_BRIGHT      1
#define TTY_DIM         2
#define TTY_UNDERLINE   3
#define TTY_BLINK       4
#define TTY_REVERSE     5
#define TTY_HIDDEN      6

/**
 * Colour definitions for tty output.
 */
#define TTY_BLACK       0
#define TTY_RED         1
#define TTY_GREEN       2
#define TTY_YELLOW      3
#define TTY_BLUE        4
#define TTY_MAGENTA     5
#define TTY_CYAN        6
#define TTY_GREY        7
#define TTY_WHITE       8

/**
 * Escape codes for setting coloured text.
 */
#define TTY_REDBLACK  "\x1b[0;31;40m"
#define TTY_GRNBLACK  "\x1b[0;32;40m"
#define TTY_YLWBLACK  "\x1b[0;33;40m"
#define TTY_BLUBLACK  "\x1b[0;34;40m"
#define TTY_MAGBLACK  "\x1b[0;35;40m"
#define TTY_CYNBLACK  "\x1b[0;36;40m"
#define TTY_GRYBLACK  "\x1b[0;37;40m"
#define TTY_WHTBLACK  "\x1b[0;38;40m"
#define TTY_RSTBLACK  "\x1b[0;37;40m"

/**
 * Escape code for ...?
 */
#define TTY_CLEARSCREEN  "\x1B[2J"


/* declare type */
struct termios;

/*------------------------------------------------------------------------*
 *  global functions                                                      *
 *------------------------------------------------------------------------*/

/**
 * @brief  Set specified tty for raw input.
 *
 * If @a oldterm is not NULL, this function stores the original termios state
 * (ie, from before calling this function) into the structure pointed to by @a oldterm.
 *
 * @param  fd  file descriptor of tty
 * @param[out]  oldterm  pointer to old termios structure
 * @return 0 on success, -1 on error
 */
int tty_setrawinput(int fd, struct termios *oldterm);

/**
 * @brief  Configure specified tty to let signals pass-through to the application.
 *
 * If @a oldterm is not NULL, this function stores the original termios state
 * (ie, from before calling this function) into the structure pointed to by @a oldterm.
 *
 * @param  fd  file descriptor of tty
 * @param[out]  oldterm  pointer to old termios structure
 * @return 0 for success, -1 on error
 */
int tty_activateSignals(int fd, struct termios *oldterm);


#if defined(__cplusplus)
}
#endif


#endif  // TTY_H
