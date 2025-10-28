/*
 ISC License

 Copyright (c) 2025, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

 Permission to use, copy, modify, and/or distribute this software for any
 purpose with or without fee is hereby granted, provided that the above
 copyright notice and this permission notice appear in all copies.

 THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.

 */

#ifndef linkBudgetOutMsg_H
#define linkBudgetOutMsg_H

/*! link budget message definition */
typedef struct {
    double CNR;                             //!< m Carrier to noise ratio at the receiver
    double bandwidth;                       //!< Hz Communication bandwidth
    double frequency;                       //!< Hz Communication frequency
    double distance;                        //!< m Distance to the ground station
    enum   id_tx;                           //!< id of the transmitter
    enum   id_rx;                           //!< id of the receiver
}LinkBudgetOutMsgPayload;
#endif /* linkBudgetOutMsg_H */
