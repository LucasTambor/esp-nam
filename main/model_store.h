#pragma once

#include "dsp.h"

/* Product model choice. A .nam file in the CoreS3 card root, or none.
 * The selection is stored in NVS and restored on boot. No model means bypass. */

/* Mount the card and load the NVS-selected model. Returns true when a model is
 * live. When false, *output_gain_db is 0 and the chain must run in bypass. */
bool model_store_prepare(float *output_gain_db);

nam::DSP *model_store_dsp(void);
const char *model_store_name(void);

/* Print the .nam names in the card root. */
int model_store_list(void);

/* "<file.nam>" loads and persists that file. "none" clears the selection and
 * frees the model. No argument prints the current selection. */
int model_store_load(const char *name);
