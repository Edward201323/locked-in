#pragma once

#include "stl.h"
#include "table_form.h"

// Of a table that is open below. The top has its own middle at the origin, the stand that of the table.
Mesh makeTableTop(const TableForm& form);
Mesh makeTableStand(const TableForm& form);
