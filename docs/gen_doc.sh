#!/bin/bash

# gen_doc.sh - Script to generate documentation using Doxygen

# Exit immediately if a command exits with a non-zero status
set -e

# Path to the Doxygen configuration file
DOXYFILE="docs/Doxyfile"

# Check if Doxyfile exists
if [ ! -f "$DOXYFILE" ]; then
    echo "Error: $DOXYFILE not found. Generating a default one..."
    doxygen -g "$DOXYFILE"
    echo "Please edit the generated Doxyfile and run this script again."
    exit 1
fi

# Run Doxygen
echo "Running Doxygen..."
doxygen "$DOXYFILE"

# The project node and the main page both use index.html. Doxygen writes both
# paths, and the browser keeps the last one. The empty path opens only the
# outer node, so the guide chapters stay collapsed. Keep the [0] path.
sed -i '/"index.html":\[\],/d' docs/html/navtreeindex*.js

echo "Documentation generated. Open docs/html/index.html in a browser."

